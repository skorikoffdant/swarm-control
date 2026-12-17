"""Position/yaw control, coordinate transforms and the local reference watchdog."""
from dataclasses import dataclass, replace
import json
import math
from .geometry import clamp, norm3, angle_delta, finite

FOLLOW_HZ = 30.0
POSE_TIMEOUT = 1.5
TWIST_TIMEOUT = 1.5
MAX_FORMATION_ERROR = .85


def limit(v, maximum):
    speed = norm3(v)
    return tuple(x * maximum / speed for x in v) if speed > maximum else tuple(v)


class VelocityController:
    def __init__(self, args):
        self.args = args

    def follow(self, position, velocity, leader_position, leader_velocity, offset):
        error = tuple(leader_position[i] + offset[i] - position[i] for i in range(3))
        command = tuple(leader_velocity[i] + self.args.kp * error[i] +
                        self.args.kd * (leader_velocity[i] - velocity[i]) for i in range(3))
        return limit(command, self.args.follower_speed_limit), norm3(error)

    def hold(self, position, velocity, anchor):
        return limit(tuple(1.0 * (anchor[i] - position[i]) - 0.5 * velocity[i]
                           for i in range(3)), 0.25)


class YawController:
    def __init__(self, args):
        self.args = args

    def command(self, target, current, sign):
        return clamp(self.args.yaw_kp * angle_delta(target, current),
                     -self.args.max_yaw_rate, self.args.max_yaw_rate) * (sign or 0.)

ZERO = (0., 0., 0.)


def _vector(v):
    if not isinstance(v, (tuple, list)) or len(v) != 3:
        raise ValueError('Expected a 3-vector')
    return tuple(finite(x, 'Reference coordinate') for x in v)


@dataclass(frozen=True)
class Reference:
    kind: str
    position: tuple = ZERO  # absolute position / hold anchor
    velocity: tuple = ZERO  # absolute FF / raw velocity
    leader: str = ''
    offset: tuple = ZERO
    offset_rate: tuple = ZERO
    yaw: float | None = None  # None = leader yaw for follow
    yaw_sign: float | None = None
    max_error: float | None = None
    raw_yaw: float = 0.
    slew: bool = True

    @classmethod
    def follow(cls, leader, offset, rate, yaw, sign, max_error):
        return cls('follow', leader=leader, offset=tuple(offset), offset_rate=tuple(rate),
                   yaw=yaw, yaw_sign=sign, max_error=max_error)

    @classmethod
    def absolute(cls, p, v, yaw, sign, max_error):
        return cls('absolute', position=tuple(p), velocity=tuple(v), yaw=yaw,
                   yaw_sign=sign, max_error=max_error)

    @classmethod
    def hold(cls, p, yaw, sign):
        return cls('hold', position=tuple(p), yaw=yaw, yaw_sign=sign)

    @classmethod
    def raw(cls, v=ZERO, yaw_rate=0., slew=False):
        return cls('raw', velocity=tuple(v), raw_yaw=yaw_rate, slew=slew)

    def encode(self, stamp_ns):
        # All fields are immutable scalars or tuples; no recursive copy is needed.
        return json.dumps({'stamp_ns': stamp_ns, **vars(self)},
                          allow_nan=False, separators=(',', ':'))

    @classmethod
    def decode(cls, text):
        d = json.loads(text)
        if not isinstance(d, dict):
            raise ValueError('Expected a reference object')
        stamp = d.pop('stamp_ns')
        if type(stamp) is not int or stamp <= 0:
            raise ValueError('Invalid reference timestamp')
        ref = cls(**d)
        if ref.kind not in ('follow', 'absolute', 'hold', 'raw'):
            raise ValueError('Unknown reference kind')
        if not isinstance(ref.leader, str) or (ref.kind == 'follow' and not ref.leader):
            raise ValueError('Invalid leader')
        if type(ref.slew) is not bool:
            raise ValueError('Invalid slew flag')
        ref = replace(ref, position=_vector(ref.position), velocity=_vector(ref.velocity),
                      offset=_vector(ref.offset), offset_rate=_vector(ref.offset_rate))
        for v in (ref.yaw, ref.yaw_sign, ref.max_error):
            if v is not None:
                finite(v, 'Reference parameter')
        finite(ref.raw_yaw, 'Reference yaw rate')
        if ref.yaw_sign not in (None, -1, 1):
            raise ValueError('Invalid yaw sign')
        if ref.kind in ('absolute', 'hold') and ref.yaw is None:
            raise ValueError('Missing absolute heading')
        if ref.kind in ('follow', 'absolute') and (ref.max_error is None or ref.max_error <= 0):
            raise ValueError('Missing tracking error bound')
        return stamp, ref

    @property
    def stationary_raw(self):
        return self.kind == 'raw' and norm3(self.velocity) == 0 and self.raw_yaw == 0


def error_for(ref, own, peers):
    """Independent tracking guard (also evaluated by the central supervisor)."""
    if ref.kind == 'follow':
        parent = peers[ref.leader]
        error = norm3(tuple(parent.position[i] + ref.offset[i] - own.position[i] for i in range(3)))
    elif ref.kind == 'absolute':
        error = norm3(tuple(ref.position[i] - own.position[i] for i in range(3)))
    else:
        return 0.
    if ref.max_error is not None and error > ref.max_error:
        kind = 'PATH tracking' if ref.kind == 'absolute' else 'formation'
        raise RuntimeError(f'{own.name}: {kind} error {error:.3f} m too high')
    return error


def evaluate(ref, own, peers, velocity: VelocityController, yaw: YawController):
    """Return world velocity, yaw rate, slew flag, tracking error."""
    if ref.kind == 'raw':
        return tuple(ref.velocity), ref.raw_yaw, ref.slew, 0.
    error = error_for(ref, own, peers)
    if ref.kind == 'follow':
        parent = peers[ref.leader]
        v = tuple(a + b for a, b in zip(parent.velocity, ref.offset_rate))
        command, _ = velocity.follow(own.position, own.velocity, parent.position, v, ref.offset)
        target = parent.yaw if ref.yaw is None else ref.yaw
    elif ref.kind == 'absolute':
        command, _ = velocity.follow(own.position, own.velocity, ref.position, ref.velocity, ZERO)
        target = ref.yaw
    elif ref.kind == 'hold':
        command = velocity.hold(own.position, own.velocity, ref.position)
        target = ref.yaw
    else:
        raise ValueError(f'Unsupported reference: {ref.kind}')
    return command, yaw.command(target, own.yaw, ref.yaw_sign), True, error

REFERENCE_TTL_NS = 500_000_000
REFERENCE_FAILURE_NS = 2_000_000_000


def fresh(agent, now):
    return (agent.position is not None and agent.quat is not None and
            agent.velocity is not None and now - agent.pose_at <= POSE_TIMEOUT and
            now - agent.vel_at <= TWIST_TIMEOUT)


class LocalLoop:
    def __init__(self, actuator, peers, args):
        self.actuator = actuator
        self.peers = peers
        self.velocity = VelocityController(args)
        self.yaw = YawController(args)
        self.actuator.speed_mode = False
        self.fault = ''
        self.reference = Reference.raw()
        self.stamp = 0

    @property
    def enabled(self):
        return self.actuator.speed_mode

    def ready(self, now_ns):
        return fresh(self.actuator, now_ns / 1e9)

    def gate(self, enabled, now_ns):
        """Switch the local velocity publisher; native actions share this owner."""
        if enabled:
            if self.fault:
                raise RuntimeError(self.fault)
            if not self.ready(now_ns):
                raise RuntimeError('Cannot enable local controller without fresh telemetry')
            self.actuator.reset_speed_history()
            self.actuator.speed_mode = True
            self.reference = Reference.raw()
            self.stamp = now_ns
            try:
                self.stop()
            except BaseException:
                self.actuator.speed_mode = False
                raise
        else:
            try:
                self.stop()
            finally:
                self.actuator.speed_mode = False
                self.reference = Reference.raw()
                self.stamp = now_ns

    def stop(self):
        if self.enabled and self.actuator.quat is not None:
            self.actuator.publish(ZERO, 0., False)

    def accept(self, stamp_ns, ref, now_ns):
        # Reject queued/out-of-order references from the previous control mode.
        if not self.enabled or self.fault or not self.stamp < stamp_ns <= now_ns:
            return False
        if now_ns - stamp_ns > REFERENCE_TTL_NS:
            return False
        if ref.kind == 'follow' and (ref.leader not in self.peers or ref.leader == self.actuator.name):
            raise ValueError(f'Invalid leader {ref.leader}')
        self.reference, self.stamp = ref, stamp_ns
        return True

    def fail(self, reason):
        if not self.fault:
            self.fault = str(reason)
        self.stop()

    def tick(self, now_ns):
        if not self.enabled:
            return
        if self.fault:
            self.stop()
            return
        try:
            if not self.ready(now_ns):
                raise RuntimeError('Local telemetry missing/stale')
            age = now_ns - self.stamp
            if age > REFERENCE_TTL_NS:
                # During native mode setup, a zero reference can legitimately
                # remain idle. A lost active reference may not run forever.
                if age > REFERENCE_FAILURE_NS and not self.reference.stationary_raw:
                    raise RuntimeError('Active reference stream timed out')
                self.stop()
                return
            if self.reference.kind == 'follow' and not fresh(self.peers[self.reference.leader], now_ns / 1e9):
                raise RuntimeError(f'{self.reference.leader}: local leader telemetry missing/stale')
            v, yaw, slew, _ = evaluate(self.reference, self.actuator, self.peers,
                                       self.velocity, self.yaw)
            self.actuator.publish(v, yaw, slew)
        except (ValueError, KeyError, TypeError, RuntimeError) as exc:
            self.fail(exc)

