import json
import time
from types import SimpleNamespace

import numpy as np
import pytest

from mpc_landing.boundary import ARENA_BOUNDS, THRESHOLDS, check_boundary
from mpc_landing.supervisor import SafeCommander
from mpc_landing.yaw_controller import compute_yawrate, wrap_to_pi


class TestBoundary:
    def test_arena_centre_is_safe(self):
        assert not check_boundary([0.0, 1.0, 0.5])

    @pytest.mark.parametrize(
        "pos",
        [
            [ARENA_BOUNDS["x_max"] - THRESHOLDS["x"] / 2, 1.0, 0.0],
            [ARENA_BOUNDS["x_min"] + THRESHOLDS["x"] / 2, 1.0, 0.0],
            [0.0, ARENA_BOUNDS["y_max"] - THRESHOLDS["y"] / 2, 0.0],
            [0.0, 1.0, ARENA_BOUNDS["z_max"] - THRESHOLDS["z"] / 2],
            [0.0, 1.0, ARENA_BOUNDS["z_min"] + THRESHOLDS["z"] / 2],
        ],
    )
    def test_near_a_wall_or_ceiling_trips(self, pos):
        assert check_boundary(pos)

    def test_floor_does_not_trip(self):
        # Landing is the point: the floor (and the pad) are never a violation.
        assert not check_boundary([0.0, 0.0, 0.0])


class FakeCommander:
    def __init__(self):
        self.setpoints = []
        self.stops = 0

    def send_setpoint(self, *args):
        self.setpoints.append(args)

    def send_stop_setpoint(self):
        self.stops += 1

    def send_notify_setpoint_stop(self, *_):
        pass


def _pose_message(pos, t):
    payload = {"pos": pos, "rot": [0, 0, 0, 1], "metadata": {"motive_timestamp": t}}
    return SimpleNamespace(payload=json.dumps(payload).encode())


class TestSafeCommander:
    def test_passes_setpoints_through_while_safe(self):
        cmd = FakeCommander()
        safe = SafeCommander(cmd)
        safe._on_message(None, None, _pose_message([0.0, 1.0, 0.0], 0.0))
        safe.send_setpoint(1.0, 2.0, 3.0, 40000)
        assert cmd.setpoints == [(1.0, 2.0, 3.0, 40000)]
        assert not safe.boundary_violated

    def test_boundary_violation_latches_and_blocks_commands(self):
        cmd = FakeCommander()
        safe = SafeCommander(cmd)
        safe._on_message(None, None, _pose_message([0.0, 1.0, 0.0], 0.0))
        safe._on_message(None, None, _pose_message([ARENA_BOUNDS["x_max"], 1.0, 0.0], 0.01))
        assert safe.boundary_violated
        safe.send_setpoint(0.0, 0.0, 0.0, 40000)
        assert cmd.setpoints == []
        assert cmd.stops >= 2

    def test_boundary_is_ignored_before_takeoff(self):
        cmd = FakeCommander()
        safe = SafeCommander(cmd)
        safe._on_message(None, None, _pose_message([ARENA_BOUNDS["x_max"], 0.05, 0.0], 0.0))
        assert not safe.boundary_violated

    def test_stale_pose_while_airborne_disarms(self):
        cmd = FakeCommander()
        safe = SafeCommander(cmd, stale_timeout=0.05)
        safe._on_message(None, None, _pose_message([0.0, 1.0, 0.0], 0.0))
        time.sleep(0.1)
        safe.send_setpoint(0.0, 0.0, 0.0, 40000)
        assert safe.boundary_violated
        assert cmd.setpoints == []


class TestYawController:
    def test_wrap_to_pi(self):
        assert wrap_to_pi(3 * np.pi / 2) == pytest.approx(-np.pi / 2)
        assert wrap_to_pi(-3 * np.pi / 2) == pytest.approx(np.pi / 2)

    def test_ccw_error_gives_negative_cflib_yawrate(self):
        # OptiTrack yaw is CCW-positive; cflib's yawrate is CW-positive.
        assert compute_yawrate(0.0, 0.2, kp=1.0) == pytest.approx(-np.degrees(0.2))

    def test_takes_the_short_way_round(self):
        assert compute_yawrate(np.radians(170), np.radians(-170), kp=1.0) < 0

    def test_output_is_saturated(self):
        assert compute_yawrate(0.0, np.pi / 2, kp=100.0, max_yawrate_deg=90.0) == -90.0
