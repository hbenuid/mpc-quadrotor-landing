import json

import numpy as np
import pytest

from mpc_landing.mqtt.parser import RigidBodyTracker, parse_rigid_body


def _payload(pos, yaw_rad=0.0, t=0.0):
    # Rotation about OptiTrack +Y (up) as an [x, y, z, w] quaternion.
    rot = [0.0, np.sin(yaw_rad / 2), 0.0, np.cos(yaw_rad / 2)]
    return json.dumps({"pos": pos, "rot": rot, "metadata": {"motive_timestamp": t}})


@pytest.mark.parametrize("deg", [0, 45, 90, 120, 179, -120])
def test_yaw_is_full_range_unlike_xyz_euler(deg):
    rb = parse_rigid_body(_payload([0, 0, 0], np.radians(deg)))
    assert rb.yaw == pytest.approx(np.radians(deg))
    # The intrinsic-XYZ middle angle is clamped to ±90°, which is why `yaw` exists.
    assert abs(rb.euler[1]) <= np.pi / 2 + 1e-9


def test_tracker_finite_differences_velocity_and_yaw_rate():
    tracker = RigidBodyTracker(yaw_rate_tau=0.0)  # no smoothing
    tracker.update(_payload([0.0, 1.0, 0.0], 0.0, t=0.0))
    rb = tracker.update(_payload([0.01, 1.0, -0.02], 0.01, t=0.01))
    np.testing.assert_allclose(rb.vel, [1.0, 0.0, -2.0])
    assert rb.yaw_rate == pytest.approx(1.0)


def test_first_sample_has_zero_velocity():
    rb = RigidBodyTracker().update(_payload([1.0, 2.0, 3.0], t=5.0))
    assert rb.vel == [0.0, 0.0, 0.0]
    assert rb.timestamp == 5.0
