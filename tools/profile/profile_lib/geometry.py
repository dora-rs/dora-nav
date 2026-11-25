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
