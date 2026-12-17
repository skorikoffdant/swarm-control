"""Current formation and geometric planning for its transitions."""
from dataclasses import dataclass
from itertools import combinations
import math
from .geometry import quintic, QUINTIC_PEAK

# Default reference spacing for wide formations.
REFERENCE_CLEARANCE = 1.8
TRANSITION_ERROR = .35


@dataclass(frozen=True)
class RoleChange:
    after_waypoint: int
    leaders: tuple
    followers: dict


def relative_offsets(positions, followers, measured=False):
    offsets = {}
    for name, leader in followers.items():
        offset = tuple(a - b for a, b in zip(positions[name], positions[leader]))
        offsets[name] = offset if measured else (*offset[:2], 0.)
    return offsets


class FormationManager:
    def __init__(self, leaders, followers, positions):
        self.leaders = tuple(leaders)
        self.followers = dict(followers)
        self.offsets = relative_offsets(positions, followers)

    def change_roles(self, event, positions):
        self.leaders = event.leaders
        self.followers = dict(event.followers)
        # Capture the actual geometry: changing leaders must not move a drone.
        self.offsets = relative_offsets(positions, self.followers, measured=True)

    def capture_offsets(self, positions):
        self.offsets = relative_offsets(positions, self.followers, measured=True)


def boundary_events(role, shape, exiting=False):
    # Restore the square before promoting a second leader on PATH exit.
    if exiting and shape is not None and shape.frame == 'world':
        return tuple(event for event in (shape, role) if event is not None)
    return tuple(event for event in (role, shape) if event is not None)


def rebase_starts(positions, leaders, completed_waypoint):
    dx, dy = completed_waypoint
    return {name: (positions[name][0] - dx, positions[name][1] - dy, positions[name][2])
            for name in leaders}


@dataclass(frozen=True)
class FormationChange:
    after_waypoint: int
    offsets: dict
    order: tuple
    via: dict
    speed: float = .25
    reference_clearance: float = REFERENCE_CLEARANCE
    frame: str = "world"
    until_waypoint: int | None = None

    def end_waypoint(self, total):
        return total if self.until_waypoint is None else self.until_waypoint


@dataclass(frozen=True)
class Segment:
    name: str
    start: tuple
    end: tuple


def segment_clearance(start, end, point):
    """Minimum horizontal distance to a stationary point along a segment."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    length2 = dx * dx + dy * dy
    t = 0. if length2 == 0 else max(0., min(1., (
        (point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length2))
    return math.hypot(start[0] + t * dx - point[0], start[1] + t * dy - point[1])


def duration_for(segment, speed):
    # Quintic smoothstep maximum derivative is 1.875, zero at both ends.
    return max(1., QUINTIC_PEAK * math.dist(segment.start, segment.end) / speed)


def sample_segment(segment, elapsed, duration):
    """Offset and offset velocity; continuous velocity and acceleration at endpoints."""
    if elapsed <= 0.:
        return segment.start, (0., 0., 0.)
    if elapsed >= duration:
        return segment.end, (0., 0., 0.)
    u = elapsed / duration
    s, derivative = quintic(u)
    ds = derivative / duration
    delta = tuple(b - a for a, b in zip(segment.start, segment.end))
    return tuple(a + s * d for a, d in zip(segment.start, delta)), tuple(ds * d for d in delta)


@dataclass(frozen=True)
class Batch:
    segments: tuple
    clearance: float


def batch_clearance(positions, segments):
    """Exact minimum horizontal reference separation for shared progress s in [0,1]."""
    ends = dict(positions)
    for seg in segments:
        if seg.start != positions[seg.name]:
            raise ValueError('Batch start does not match previous reference')
        ends[seg.name] = seg.end
    return min((segment_clearance(
        tuple(x - y for x, y in zip(positions[a], positions[b])),
        tuple(x - y for x, y in zip(ends[a], ends[b])), (0., 0., 0.))
        for a, b in combinations(positions, 2)), default=math.inf)


def plan_batches(leader, offsets, event):
    """Greedy synchronized batches; stationary agents are included in every check.

    This is not a general path planner. If no safe subset is found, reject the
    event; the user can specify alternative via points/order.
    """
    if (set(offsets) != set(event.offsets) or set(event.order) != set(offsets)
            or len(event.order) != len(offsets) or leader in offsets):
        raise ValueError('Formation change must specify all followers exactly once')
    positions = {leader: (0., 0., 0.), **offsets}
    limit = event.reference_clearance
    if batch_clearance(positions, ()) < limit - 1e-9:
        raise ValueError('Initial reference clearance below configured limit')
    pending = {n: list((*event.via.get(n, ()), event.offsets[n])) for n in event.order}
    batches = []
    while any(pending.values()):
        candidates = []
        for name in event.order:
            # Skip only numerically identical points. Small corrections can share
            # a batch with long movements without adding an extra stop.
            while pending[name] and math.dist(positions[name], pending[name][0]) <= 1e-8:
                pending[name].pop(0)
            if pending[name]:
                candidates.append(Segment(name, positions[name], pending[name][0]))
        if not candidates:
            break
        if batch_clearance(positions, candidates) >= limit - 1e-9:
            chosen = candidates
        else:
            chosen = []
            for seg in candidates:
                trial = [*chosen, seg]
                if batch_clearance(positions, trial) >= limit - 1e-9:
                    chosen = trial
        if not chosen:
            raise ValueError('No safe parallel batch found; change order or via points')
        clearance = batch_clearance(positions, chosen)
        batches.append(Batch(tuple(chosen), clearance))
        for seg in chosen:
            positions[seg.name] = seg.end
            pending[seg.name].pop(0)
    return tuple(batches)


def batch_duration(batch, speed):
    return max(duration_for(seg, speed) for seg in batch.segments)


def adaptive_scale(error):
    """Full rate below 10 cm; smoothly slow to zero by 23 cm."""
    if not math.isfinite(error) or error < 0:
        raise ValueError('Invalid tracking error')
    u = max(0., min(1., (error - .10) / .13))
    return 1. - u * u * (3. - 2. * u)


@dataclass
class AdaptiveClock:
    duration: float
    elapsed: float = 0.
    scale: float = 0.

    def advance(self, dt, error):
        """All agents share one phase. Slow immediately, recover gradually.

        Cap wall-clock step after scheduling stalls. Rate is the actual phase
        derivative for the step, including the final truncated step.
        """
        dt = max(0., min(.10, dt))
        if dt == 0. or self.elapsed >= self.duration:
            self.scale = 0.
            return self.elapsed, 0.
        self.scale = min(adaptive_scale(error), self.scale + 2. * dt)
        increment = min(self.duration - self.elapsed, dt * self.scale)
        self.elapsed += increment
        return self.elapsed, increment / dt


def sample_batch(batch, elapsed, duration, phase_rate):
    offsets, rates = {}, {}
    for seg in batch.segments:
        p, v = sample_segment(seg, elapsed, duration)
        offsets[seg.name] = p
        rates[seg.name] = tuple(x * phase_rate for x in v)
    return offsets, rates
