"""Stage 6: PX4 (NED/FRD) <-> ROS map (ENU/FLU) conversions used by the pose bridge and sim VIO."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ahppa_nav', 'core'))
from frames import (enu_flu_to_ned_frd_quat, ned_frd_to_enu_flu_quat, ned_to_enu_pos,  # noqa: E402
                    enu_to_ned_pos, mat_to_quat, quat_to_mat, rotz, yaw_of)


def test_position_axes():
    assert np.allclose(ned_to_enu_pos([1, 2, -3]), [2, 1, 3])      # north 1 m -> map y 1 m
    assert np.allclose(enu_to_ned_pos(ned_to_enu_pos([0.3, -4, 1.5])), [0.3, -4, 1.5])


def test_heading():
    # facing east: ENU yaw 0, NED yaw +90
    assert math.isclose(yaw_of(enu_flu_to_ned_frd_quat([1.0, 0, 0, 0])), math.pi / 2, abs_tol=1e-9)
    # ENU yaw +30 (CCW from east) == NED yaw 60 (CW from north)
    q = mat_to_quat(rotz(math.radians(30)))
    assert math.isclose(math.degrees(yaw_of(enu_flu_to_ned_frd_quat(q))), 60, abs_tol=1e-6)


def test_round_trip_and_body_axis():
    rng = np.random.default_rng(1)
    for _ in range(100):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        q = q if q[0] >= 0 else -q
        assert np.allclose(ned_frd_to_enu_flu_quat(enu_flu_to_ned_frd_quat(q)), q, atol=1e-9)
        # the body forward axis points the same way in both conventions
        fwd_enu = quat_to_mat(q)[:, 0]
        fwd_ned = quat_to_mat(enu_flu_to_ned_frd_quat(q))[:, 0]
        assert np.allclose(enu_to_ned_pos(fwd_enu), fwd_ned, atol=1e-9)


def test_tilt_preserved():
    # 20 deg roll in FLU stays a 20 deg tilt after conversion
    a = math.radians(20)
    q = np.array([math.cos(a / 2), math.sin(a / 2), 0, 0])
    R = quat_to_mat(enu_flu_to_ned_frd_quat(q))
    tilt = math.degrees(math.acos(abs(R[2, 2])))
    assert math.isclose(tilt, 20, abs_tol=1e-6)
