"""AHPPA Stage 6: frame conversions between PX4 (NED world, FRD body) and ROS (ENU world, FLU body).

Both maps are their own inverse:  P swaps x/y and flips z (NED <-> ENU),
F flips y and z (FRD <-> FLU).  So R_enu_flu = P R_ned_frd F and back.
Quaternions are (w, x, y, z), Hamiltonian, body -> world.
"""
import math
import numpy as np

P = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
F = np.diag([1.0, -1.0, -1.0])


def quat_to_mat(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def mat_to_quat(R):
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = (0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s)
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = ((R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s)
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = ((R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s)
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = ((R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s)
    q = np.array(q)
    q /= np.linalg.norm(q)
    return q if q[0] >= 0 else -q


def ned_to_enu_pos(p):
    return P @ np.asarray(p, float)


def enu_to_ned_pos(p):
    return P @ np.asarray(p, float)


def ned_frd_to_enu_flu_quat(q):
    return mat_to_quat(P @ quat_to_mat(q) @ F)


def enu_flu_to_ned_frd_quat(q):
    return mat_to_quat(P @ quat_to_mat(q) @ F)


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


if __name__ == '__main__':
    # self-test: ENU yaw 0 (facing east, x) == NED yaw +90 deg (facing east)
    q_enu = np.array([1.0, 0, 0, 0])
    q_ned = enu_flu_to_ned_frd_quat(q_enu)
    assert abs(math.degrees(yaw_of(q_ned)) - 90) < 1e-6, yaw_of(q_ned)
    # round trip on a random attitude
    rng = np.random.default_rng(0)
    for _ in range(200):
        q = rng.normal(size=4); q /= np.linalg.norm(q); q = q if q[0] >= 0 else -q
        back = ned_frd_to_enu_flu_quat(enu_flu_to_ned_frd_quat(q))
        assert np.allclose(back, q, atol=1e-9)
        R = quat_to_mat(q)
        assert np.allclose(R @ R.T, np.eye(3), atol=1e-9)
    # ENU yaw +30 deg (counter-clockwise from east) == NED yaw 60 deg (clockwise from north)
    q30 = mat_to_quat(rotz(math.radians(30)))
    assert abs(math.degrees(yaw_of(enu_flu_to_ned_frd_quat(q30))) - 60) < 1e-6
    # nose-up pitch in FLU (+y rotation is nose DOWN in FLU) -- check body x direction survives
    Rf = quat_to_mat(enu_flu_to_ned_frd_quat(q30))
    assert np.allclose(Rf[:, 0], P @ quat_to_mat(q30)[:, 0])
    assert np.allclose(ned_to_enu_pos([1, 2, -3]), [2, 1, 3])
    print('frames selftest: OK')
