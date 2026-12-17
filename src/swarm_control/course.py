"""Course-relative offsets and synchronized rigid rotations (ROS-independent)."""
from dataclasses import replace
from itertools import combinations
import math
from .geometry import angle_delta, rotate_xy, quintic, QUINTIC_PEAK
from .formation import AdaptiveClock, TRANSITION_ERROR
from .safety import check_rotation_walls
from .world import pre_turn, STILL_SPEED, TURN_TIMEOUT
import time
from .timing import run_maneuver


def leg_course(waypoints, index):
    """Nominal heading of zero-based leg; route starts at (0,0)."""
    previous = waypoints[index - 1] if index else (0., 0.)
    target = waypoints[index]
    return math.atan2(target[1] - previous[1], target[0] - previous[0])


def event_in_world(event, heading):
    if event.frame == 'world':
        return event
    return replace(event, frame='world',
                   offsets={n: rotate_xy(p, heading) for n, p in event.offsets.items()},
                   via={n: tuple(rotate_xy(p, heading) for p in points)
                        for n, points in event.via.items()})


def rotation_clearance(offsets):
    """Rigid planar rotation preserves every pairwise reference separation."""
    points = [(0., 0., 0.), *offsets.values()]
    return min((math.dist(a[:2], b[:2]) for a, b in combinations(points, 2)), default=math.inf)


def rotation_duration(offsets, start, end, speed):
    if not math.isfinite(speed) or speed <= 0.:
        raise ValueError('Rotation speed must be positive and finite')
    radius = max((math.hypot(*p[:2]) for p in offsets.values()), default=0.)
    return max(1., QUINTIC_PEAK * radius * abs(angle_delta(end, start)) / speed)


def sample_rotation(offsets, start, end, elapsed, duration, phase_rate):
    """Quintic angular interpolation, including omega cross offset feedforward."""
    u = max(0., min(1., elapsed / duration))
    delta = angle_delta(end, start)
    progress, derivative = quintic(u)
    theta = end if u >= 1. else start + delta * progress
    omega = delta * derivative / duration * phase_rate
    targets = {n: rotate_xy(p, theta) for n, p in offsets.items()}
    rates = {n: (-omega * p[1], omega * p[0], 0.) for n, p in targets.items()}
    return theta, targets, rates

def turn_course(group, event, start, course):
    """Rotate the whole formation around the stopped leader, then settle."""
    if abs(angle_delta(course, start)) < 1e-8:
        pre_turn(group, course)
        return course
    if len(group.leaders) != 1 or set(group.followers) != set(event.offsets):
        raise RuntimeError('Course rotation requires unchanged single-leader roles')
    group.safety.check()
    leader, agent = next(iter(group.leaders.items()))
    if rotation_clearance(event.offsets) < event.reference_clearance - 1e-9:
        raise RuntimeError('Course rotation reference clearance too small')
    # Ensure the leader is in velocity mode after native GoTo.
    if not agent.speed_mode:
        group.enable_speed([agent])
    anchors = {leader: tuple(agent.position)}
    check_rotation_walls(anchors[leader], event.offsets, start, course, group.config.walls, group.config.wall_reference)
    speed = min(event.speed, .5 * group.args.follower_speed_limit)
    duration = rotation_duration(event.offsets, start, course, speed)
    clock = AdaptiveClock(duration)
    _, targets, _ = sample_rotation(event.offsets, start, course, 0., duration, 0.)
    previous = None
    started = time.monotonic()
    print(f'COURSE ROTATION: {math.degrees(start):.1f} -> {math.degrees(course):.1f} deg | '
          f'nominal={duration:.1f} s | clearance={rotation_clearance(event.offsets):.2f} m', flush=True)
    def tick(now, log):
        nonlocal previous, targets
        lag = max((math.dist(a.position, tuple(x + y for x, y in zip(agent.position, targets[n])))
                   for n, a in group.followers.items()), default=0.)
        if lag > TRANSITION_ERROR:
            raise RuntimeError(f'Course rotation tracking error {lag:.3f} m too high')
        elapsed, scale = clock.advance(0. if previous is None else now - previous, lag)
        previous = now
        heading, targets, rates = sample_rotation(event.offsets, start, course, elapsed, duration, scale)
        group.hold_leaders(anchors, heading)
        errors = group.track(heading, offsets=targets, offset_rates=rates, max_error=TRANSITION_ERROR)
        max_error = max(errors.values(), default=0.)
        yaw_error = max(abs(angle_delta(course, a.yaw)) for a in group.agents.values())
        stable = (elapsed >= duration and max_error < .12 and group.max_speed() < STILL_SPEED and
                  yaw_error < math.radians(7.) and math.dist(agent.position, anchors[leader]) < .18)
        if log:
            print(f'  rotate: {100.*elapsed/duration:.0f}% heading={math.degrees(heading):.1f} deg '
                  f'error={max_error:.2f} m speed={group.max_speed():.2f} m/s phase_rate={scale:.2f}', flush=True)
        return stable

    run_maneuver(group, tick, 4. * duration + TURN_TIMEOUT + 1., .8,
                 'Course rotation did not settle')
    group.formation.offsets.update(targets)
    agent.publish((0., 0., 0.), 0., False)
    print(f'COURSE ROTATION complete | elapsed={time.monotonic()-started:.1f} s | '
          f'world offsets={targets}', flush=True)
    return course
