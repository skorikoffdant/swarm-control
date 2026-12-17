"""Arc-length path references for a single-leader column; no ROS dependencies."""
from dataclasses import dataclass
from bisect import bisect_right
from itertools import combinations
import math
from .geometry import sample_count
from .geometry import angle_delta
from .formation import adaptive_scale, TRANSITION_ERROR
from .safety import WALL_REFERENCE, wall_distance
from .world import pre_turn, STILL_SPEED, TURN_TIMEOUT
import time
from .timing import run_maneuver

@dataclass(frozen=True)
class Piece:
    start: tuple
    heading: float
    length: float
    curvature: float = 0.

    def sample(self, distance):
        u = max(0., min(self.length, distance))
        h = self.heading + self.curvature * u
        x, y = self.start
        if self.curvature:
            x += (math.sin(h) - math.sin(self.heading)) / self.curvature
            y += (math.cos(self.heading) - math.cos(h)) / self.curvature
        else:
            x += u * math.cos(h)
            y += u * math.sin(h)
        return (x, y), h


class ColumnPath:
    def __init__(self, points, offsets, radius, altitude):
        """points[0] is the stopped leader; negative s covers the initial tail."""
        points = tuple(tuple(p[:2]) for p in points)
        if len(points) < 2 or not math.isfinite(radius) or radius <= 0.:
            raise ValueError('PATH needs at least one leg and a positive corner radius')
        self.distances = {n: -p[0] for n, p in offsets.items()}
        if not self.distances or any(p[0] >= 0 or abs(p[1]) > 1e-8 or abs(p[2]) > 1e-8 for p in offsets.values()):
            raise ValueError('PATH requires a column with negative X offsets and zero Y/Z')
        self.tail = max(self.distances.values())
        self.altitude = altitude
        lengths = [math.dist(a, b) for a, b in zip(points, points[1:])]
        if any(l < 1e-6 for l in lengths):
            raise ValueError('PATH legs must have nonzero length')
        headings = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(points, points[1:])]
        trims = [0.] * len(points)
        turns = [0.] * len(points)
        for i in range(1, len(points) - 1):
            delta = angle_delta(headings[i], headings[i - 1])
            if abs(delta) > math.pi - 1e-5:
                raise ValueError('PATH cannot round a U-turn; add intermediate waypoints')
            if abs(delta) > 1e-8:
                trims[i] = radius * math.tan(abs(delta) / 2.)
                turns[i] = delta
        if any(trims[i] + trims[i + 1] >= l - 1e-6 for i, l in enumerate(lengths)):
            raise ValueError('PATH corner radius too large for adjacent legs')
        pieces = []
        h = headings[0]
        pieces.append(Piece((points[0][0] - self.tail * math.cos(h), points[0][1] - self.tail * math.sin(h)), h, self.tail))
        for i, (l, h) in enumerate(zip(lengths, headings)):
            a = points[i]
            start = (a[0] + trims[i] * math.cos(h), a[1] + trims[i] * math.sin(h))
            line = Piece(start, h, l - trims[i] - trims[i + 1])
            pieces.append(line)
            if turns[i + 1]:
                entry, _ = line.sample(line.length)
                pieces.append(Piece(entry, h, radius * abs(turns[i + 1]), math.copysign(1. / radius, turns[i + 1])))
        self.pieces = tuple(pieces)
        starts = [-self.tail]
        for piece in pieces:
            starts.append(starts[-1] + piece.length)
        self.starts = tuple(starts)
        self.length = starts[-1]
        # At completion all followers must have cleared the last curved section.
        if lengths[-1] - trims[-2] < self.tail - 1e-8:
            raise ValueError('PATH final straight must be at least as long as the column')

    def turn_intervals(self):
        """Progress ranges where ANY agent is on a curved piece."""
        return tuple(sorted((max(0., self.starts[i] + d), min(self.length, self.starts[i + 1] + d))
                            for i, p in enumerate(self.pieces) if p.curvature
                            for d in (0., *self.distances.values())
                            if self.starts[i + 1] + d >= 0. and self.starts[i] + d <= self.length))

    def sample(self, s):
        s = max(-self.tail, min(self.length, s))
        i = min(len(self.pieces) - 1, bisect_right(self.starts, s) - 1)
        p, h = self.pieces[i].sample(s - self.starts[i])
        return (*p, self.altitude), h

    def references(self, leader, progress, speed):
        result = {}
        for n, d in {leader: 0., **self.distances}.items():
            p, h = self.sample(progress - d)
            result[n] = (p, (speed * math.cos(h), speed * math.sin(h), 0.), h)
        return result

    def preflight(self, leader, reference_clearance, walls=(), wall_reference=WALL_REFERENCE):
        """Conservative sampled lower bounds, using arc-length Lipschitz bounds.

        Each reference travels <= ds, pair distance changes <= 2 ds;
        wall distance changes <= ds. Subtract the maximum unsampled variation.
        """
        count = sample_count(self.length)
        step = self.length / count
        pair = wall = math.inf
        for i in range(count + 1):
            points = [r[0] for r in self.references(leader, i * step, 0.).values()]
            pair = min(pair, *(math.dist(a[:2], b[:2]) for a, b in combinations(points, 2)))
            if walls:
                wall = min(wall, *(wall_distance(p, w) for p in points for w in walls))
        pair -= step
        wall -= step / 2
        if pair < reference_clearance - 1e-9:
            raise ValueError(f'PATH reference clearance {pair:.3f} m below {reference_clearance:g} m; increase corner radius/spacing')
        if wall < wall_reference - 1e-9:
            raise ValueError(f'PATH wall reference clearance {wall:.3f} m below {wall_reference:g} m')
        return pair, wall


@dataclass
class PathProgress:
    """Shared virtual leader progress, slowed by measured tracking lag."""
    length: float
    max_speed: float
    progress: float = 0.
    speed: float = 0.
    accel: float = .30
    turn_speed: float = None
    turn_intervals: tuple = ()

    def speed_limit(self, dt=0.):
        """Brake ahead of the first upcoming turn of any drone.

        Use the braking envelope plus one control-step lookahead; the shared
        progress clock keeps the spatial offsets unchanged during slowdown.
        """
        limit = self.max_speed
        if self.turn_speed is None:
            return limit
        for start, end in self.turn_intervals:
            if self.progress > end + 1e-9:
                continue
            distance = max(0., start - self.progress - self.max_speed * dt)
            limit = min(limit, math.sqrt(self.turn_speed ** 2 + 2 * self.accel * distance))
        return limit

    def advance(self, dt, error):
        dt = max(0., min(.10, dt))
        remaining = max(0., self.length - self.progress)
        if dt == 0. or remaining <= 0.:
            if remaining <= 0.:
                self.speed = 0.
            return self.progress, 0.
        desired = min(self.speed_limit(dt) * adaptive_scale(error), math.sqrt(2 * self.accel * remaining))
        # Slow immediately if tracking degrades; ramp up gently.
        speed = min(desired, self.speed + self.accel * dt)
        ds = min(remaining, speed * dt)
        self.progress += ds
        self.speed = ds / dt
        return self.progress, self.speed

def follow_path(group, event, next_course):
    """Activate PATH after the stopped, world-space reshape. No rigid turns."""
    if len(group.leaders) != 1 or set(group.followers) != set(event.offsets):
        raise RuntimeError('PATH requires one leader and unchanged column roles')
    pre_turn(group, next_course)
    leader, agent = next(iter(group.leaders.items()))
    # Anchor to the settled leader; retain exact nominal leg directions.
    config = group.config
    end = event.end_waypoint(len(config.waypoints))
    remaining = config.waypoints[event.after_waypoint - 1:end]
    origin = remaining[0]
    points = [(agent.position[0] + p[0] - origin[0],
               agent.position[1] + p[1] - origin[1]) for p in remaining]
    path = ColumnPath(points, event.offsets, config.path_corner_radius, agent.position[2])
    pair, wall = path.preflight(leader, config.reference_clearance,
                                config.walls, config.wall_reference)
    if not all(a.speed_mode for a in group.agents.values()):
        raise RuntimeError('PATH requires SPEED mode on all drones')
    speeds = group.config.speeds or {}
    speed = min(speeds.get('path_straight', min(group.args.leader_speed, .4)),
                .5 * group.args.follower_speed_limit)
    turn_speed = min(speeds.get('path_turn', speed), speed)
    # Respect the yaw-rate limit as well as the translational limit.
    turn_speed = min(turn_speed, group.config.path_corner_radius * getattr(group.args, 'max_yaw_rate', .75))
    clock = PathProgress(path.length, speed, turn_speed=turn_speed, turn_intervals=path.turn_intervals())
    refs = path.references(leader, 0., 0.)
    previous = None
    started = time.monotonic()
    print(f'PATH FRAME active | length={path.length:.2f} m | speed={speed:.2f} m/s | '
          f'turn speed={turn_speed:.2f} m/s | pair clearance>={pair:.2f} m | wall clearance>={wall:.2f} m', flush=True)
    def tick(now, log):
        nonlocal previous, refs
        lag = max(math.dist(group.agents[n].position, r[0]) for n, r in refs.items())
        if lag > TRANSITION_ERROR:
            raise RuntimeError(f'PATH tracking error {lag:.3f} m too high')
        progress, rate = clock.advance(0. if previous is None else now - previous, lag)
        previous = now
        refs = path.references(leader, progress, rate)
        errors = group.track_path(refs)
        max_error = max(errors.values())
        yaw_error = max(abs(angle_delta(r[2], group.agents[n].yaw)) for n, r in refs.items())
        stable = (progress >= path.length and max_error < .12 and
                  group.max_speed() < STILL_SPEED and yaw_error < math.radians(7.))
        if log:
            headings = {name: round(math.degrees(ref[2])) for name, ref in refs.items()}
            print(f'  path: {progress:.2f}/{path.length:.2f} m | error={max_error:.2f} m | '
                  f'rate={rate:.2f} m/s | yaw={headings}', flush=True)
        return stable

    run_maneuver(group, tick, 4. * path.length / min(speed, turn_speed) + TURN_TIMEOUT,
                 .8, 'PATH did not finish and settle')
    print(f'PATH complete | elapsed={time.monotonic()-started:.1f} s', flush=True)
    return path, leader
