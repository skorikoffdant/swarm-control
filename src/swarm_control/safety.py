"""Reference clearance checks and live collision/telemetry guards."""
import math
from .geometry import sample_count
import time
from itertools import combinations
from .controllers import POSE_TIMEOUT, TWIST_TIMEOUT
from .geometry import angle_delta, rotate_xy

MIN_SEPARATION = 1.0
WALL_REFERENCE = .80
WALL_LIVE = .45


def wall_distance(point, wall):
    """Horizontal distance to an axis-aligned rectangle [xmin,ymin,xmax,ymax]."""
    x, y = point[:2]
    a, b, c, d = wall
    return math.hypot(max(a - x, 0., x - c), max(b - y, 0., y - d))


def check_wall_segments(segments, walls, wall_reference=WALL_REFERENCE):
    """Conservative wall clearance for straight WORLD/reshape references.

    Does not replace the live telemetry guard or predict physics deviation.
    """
    if not walls:
        return
    for a, b in segments:
        length = math.dist(a[:2], b[:2])
        count = sample_count(length)
        for i in range(count + 1):
            point = tuple(x + (y - x) * i / count for x, y in zip(a, b))
            distance = min(wall_distance(point, w) for w in walls) - length / (2 * count)
            if distance < wall_reference - 1e-9:
                raise ValueError(f'WORLD/reshape wall reference clearance {distance:.3f} m below {wall_reference:g} m')


def check_rotation_walls(anchor, offsets, start, end, walls, wall_reference=WALL_REFERENCE):
    """Conservative wall check for circular COURSE references, not chords."""
    if not walls:
        return
    delta = angle_delta(end, start)
    for offset in ((0., 0., 0.), *offsets.values()):
        length = abs(delta) * math.hypot(*offset[:2])
        count = sample_count(length)
        for i in range(count + 1):
            v = rotate_xy(offset, start + delta * i / count)
            point = tuple(a + b for a, b in zip(anchor, v))
            distance = min(wall_distance(point, w) for w in walls) - length / (2 * count)
            if distance < wall_reference - 1e-9:
                raise ValueError(f'COURSE wall reference clearance {distance:.3f} m below {wall_reference:g} m')


class StaleTelemetry(RuntimeError):
    pass


class SafetyMonitor:
    def __init__(self, agents, min_separation=MIN_SEPARATION, walls=()):
        self.agents = agents
        self.min_separation = min_separation
        self.walls = walls

    def check(self):
        now = time.monotonic()
        for a in self.agents.values():
            if now - a.pose_at > POSE_TIMEOUT:
                raise StaleTelemetry(f'{a.name}: missing/stale pose')
            if now - a.vel_at > TWIST_TIMEOUT:
                raise StaleTelemetry(f'{a.name}: missing/stale twist')
        for a in self.agents.values():
            if any(wall_distance(a.position, w) < WALL_LIVE for w in self.walls):
                raise RuntimeError(f'{a.name}: wall clearance below {WALL_LIVE} m')
        for a, b in combinations(self.agents.values(), 2):
            if math.dist(a.position[:2], b.position[:2]) < self.min_separation:
                raise RuntimeError(f'{a.name} and {b.name}: separation below {self.min_separation} m')
