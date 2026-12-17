"""Pure numeric helpers shared by planning, validation and control."""
import math

QUINTIC_PEAK = 1.875


def quintic(u):
    return u ** 3 * (10. + u * (-15. + 6. * u)), 30. * u * u * (1. - u) ** 2


def sample_count(length):
    return max(1, math.ceil(length / .02))


def finite(value, label, lo=-math.inf, hi=math.inf):
    if type(value) not in (int, float) or not math.isfinite(value) or not lo <= value <= hi:
        raise ValueError(f'{label} must be a finite number' +
                         (f' in {lo:g}..{hi:g}' if math.isfinite(lo) or math.isfinite(hi) else ''))
    return float(value)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def norm3(x):
    return math.sqrt(sum(v * v for v in x))


def rotated(q, v, inverse=False):
    """Rotate a 3-vector by unit quaternion (x,y,z,w); inverse for world->body."""
    qx, qy, qz, qw = q
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-6:
        raise RuntimeError('Invalid orientation quaternion')
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    if inverse:
        qx, qy, qz = -qx, -qy, -qz
    cx = qy * v[2] - qz * v[1]
    cy = qz * v[0] - qx * v[2]
    cz = qx * v[1] - qy * v[0]
    c2x = qy * cz - qz * cy
    c2y = qz * cx - qx * cz
    c2z = qx * cy - qy * cx
    return (v[0] + 2 * qw * cx + 2 * c2x,
            v[1] + 2 * qw * cy + 2 * c2y,
            v[2] + 2 * qw * cz + 2 * c2z)


def heading(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def angle_delta(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def rotate_xy(offset, heading):
    x, y, z = offset
    c, s = math.cos(heading), math.sin(heading)
    # Exact cardinal directions keep the reference geometry readable.
    if abs(c) < 1e-15:
        c = 0.
    if abs(s) < 1e-15:
        s = 0.
    return (c * x - s * y, s * x + c * y, z)


