"""Pose geometry. A pose is (xyz, rpy), rpy in radians, R = Rz(yaw) Ry(pitch) Rx(roll)."""
import math


def rot(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def rpy_from_rot(R):
    sp = max(-1.0, min(1.0, -R[2][0]))
    pitch = math.asin(sp)
    if abs(sp) < 1.0 - 1e-12:
        return (math.atan2(R[2][1], R[2][2]), pitch, math.atan2(R[1][0], R[0][0]))
    # gimbal lock: fold roll into yaw (roll = 0)
    return (0.0, pitch, math.atan2(-R[0][1], R[1][1]))


def quat(rpy):
    r, p, y = (a / 2.0 for a in rpy)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def _mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _apply(R, v):
    return tuple(sum(R[i][k] * v[k] for k in range(3)) for i in range(3))


def compose(a, b):
    """b is expressed in frame a; return b in a's parent frame (T_parent_b = T_parent_a * T_a_b)."""
    Ra, Rb = rot(a[1]), rot(b[1])
    t = _apply(Ra, b[0])
    xyz = tuple(a[0][i] + t[i] for i in range(3))
    return (xyz, rpy_from_rot(_mul(Ra, Rb)))


def inverse(p):
    R = rot(p[1])
    Rt = [[R[j][i] for j in range(3)] for i in range(3)]
    t = _apply(Rt, p[0])
    return (tuple(-c for c in t), rpy_from_rot(Rt))


def ackermann_inner_angle(centre, wheelbase, track_width):
    """The inner front wheel angle of an Ackermann centre (bicycle) steering angle, same sign:
    atan(tan|c| / (1 - T tan|c| / (2 L))). The Hunter SE base steers by this angle and its driver caps it
    (modules/chassis/hunter_dora, agilex_hunter_node steering.center_to_inner). Beyond the inner wheel's
    90 degrees it is pi/2."""
    t = math.tan(abs(centre))
    if t == 0:
        return 0.0
    d = 1.0 - track_width * t / (2.0 * wheelbase)
    return math.copysign(math.atan(t / d) if d > 0 else math.pi / 2, centre)


def grow_polygon(footprint, d):
    """Offset a convex polygon outward by d (mitred corners), either winding."""
    n = len(footprint)
    area = sum(footprint[i][0] * footprint[(i + 1) % n][1] - footprint[(i + 1) % n][0] * footprint[i][1]
               for i in range(n))
    sign = 1.0 if area < 0 else -1.0   # outward normal of edge (dx, dy): (dy, -dx) for counter-clockwise

    def normal(a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        return (-sign * dy / length, sign * dx / length)

    out = []
    for i in range(n):
        n1 = normal(footprint[i - 1], footprint[i])
        n2 = normal(footprint[i], footprint[(i + 1) % n])
        k = d / (1.0 + n1[0] * n2[0] + n1[1] * n2[1])
        out.append([round(float(footprint[i][0] + k * (n1[0] + n2[0])), 12) + 0.0,
                    round(float(footprint[i][1] + k * (n1[1] + n2[1])), 12) + 0.0])
    return out
