import math
import random

from profile_lib.geometry import compose, inverse, quat, rot, rpy_from_rot


def mat4(p):
    (x, y, z), rpy = p
    R = rot(rpy)
    return [R[0] + [x], R[1] + [y], R[2] + [z], [0.0, 0.0, 0.0, 1.0]]


def mm(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def minv(T):
    R = [[T[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(R[i][k] * T[k][3] for k in range(3)) for i in range(3)]
    return [R[0] + [t[0]], R[1] + [t[1]], R[2] + [t[2]], [0.0, 0.0, 0.0, 1.0]]


def assert_pose_matches(p, T, tol=1e-9):
    M = mat4(p)
    for i in range(4):
        for j in range(4):
            assert abs(M[i][j] - T[i][j]) < tol, (i, j, M, T)


def test_inverse_of_tracer_mount():
    (x, y, z), rpy = inverse(((0.03, 0, 0.414), (0, 0, 0)))
    assert (x, y, z) == (-0.03, 0.0, -0.414) or all(
        abs(a - b) < 1e-12 for a, b in zip((x, y, z), (-0.03, 0, -0.414)))
    assert all(abs(a) < 1e-12 for a in rpy)


def test_tracer_odom_robo():
    mount = ((0.03, 0, 0.414), (0, 0, 0))
    imu = ((0.011, 0.02329, -0.04412), (0, 0, 0))
    xyz, rpy = compose(mount, imu)
    for a, b in zip(xyz, (0.041, 0.02329, 0.36988)):
        assert abs(a - b) < 1e-9
    assert all(abs(a) < 1e-12 for a in rpy)


def test_go2_tilted_mount():
    base_link = ((0, 0, 0.30), (0, 0, 0))
    lidar_in_bl = ((0.15825, 0, 0.14451), (0, 0.2618, 0))
    got = compose(base_link, lidar_in_bl)
    expect = mm(mat4(base_link), mat4(lidar_in_bl))
    assert_pose_matches(got, expect)
    assert_pose_matches(inverse(got), minv(expect))
    # also with a non-trivial yaw/roll to exercise the full ZYX product
    a = ((0.1, -0.2, 0.3), (0.3, -0.4, 1.1))
    b = ((-0.5, 0.25, 0.05), (-0.2, 0.6, -0.7))
    assert_pose_matches(compose(a, b), mm(mat4(a), mat4(b)))
    assert_pose_matches(inverse(a), minv(mat4(a)))


def test_quat_of_yaw_4_4_deg():
    q = quat((0, 0, math.radians(4.4)))
    for a, b in zip(q, (0, 0, 0.0383878, 0.9992629)):
        assert abs(a - b) < 1e-6


def test_rpy_roundtrip():
    rnd = random.Random(1234)
    lim = math.pi / 2 - 0.05
    for _ in range(50):
        r = (rnd.uniform(-math.pi, math.pi) * 0.99, rnd.uniform(-lim, lim),
             rnd.uniform(-math.pi, math.pi) * 0.99)
        out = rpy_from_rot(rot(r))
        assert all(abs(a - b) < 1e-9 for a, b in zip(out, r))
        assert -math.pi / 2 < out[1] < math.pi / 2
