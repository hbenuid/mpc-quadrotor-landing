import numpy as np
import pytest

from mpc_landing.guidance import (
    APPROACH_CONE_BASE_RADIUS_M,
    APPROACH_CONE_HALF_ANGLE_DEG,
    is_in_approach_cone,
    landing_reference,
    static_reference,
    tracking_reference,
)

N, DT = 50, 0.02
PAD = (1.0, 0.2, -1.0)


def _state(pos, vel=(0.0, 0.0, 0.0), yaw_rate=0.0):
    return {"pos": list(pos), "vel": list(vel), "yaw_rate": yaw_rate}


class TestApproachCone:
    def test_directly_above_pad_is_inside(self):
        assert is_in_approach_cone((PAD[0], PAD[1] + 1.0, PAD[2]), PAD)

    def test_radius_grows_with_altitude(self):
        offset = 0.3
        low = (PAD[0] + offset, PAD[1] + 0.2, PAD[2])
        high = (PAD[0] + offset, PAD[1] + 1.5, PAD[2])
        assert not is_in_approach_cone(low, PAD)
        assert is_in_approach_cone(high, PAD)

    def test_boundary_matches_frustum_formula(self):
        altitude = 0.8
        radius = APPROACH_CONE_BASE_RADIUS_M + altitude * np.tan(
            np.radians(APPROACH_CONE_HALF_ANGLE_DEG)
        )
        inside = (PAD[0] + radius - 1e-3, PAD[1] + altitude, PAD[2])
        outside = (PAD[0] + radius + 1e-3, PAD[1] + altitude, PAD[2])
        assert is_in_approach_cone(inside, PAD)
        assert not is_in_approach_cone(outside, PAD)


class TestTrackingReference:
    def test_constant_velocity_prediction_is_a_straight_line(self):
        limo = _state(PAD, vel=(0.4, 0.0, 0.1))
        ref = tracking_reference(_state((0, 1, 0)), limo, N, DT)
        assert ref.shape == (N + 1, 6)
        t = np.arange(N + 1) * DT
        np.testing.assert_allclose(ref[:, 0], PAD[0] + 0.4 * t)
        np.testing.assert_allclose(ref[:, 4], PAD[2] + 0.1 * t)
        np.testing.assert_allclose(ref[:, 2], PAD[1] + 0.5)  # hold 0.5 m above the pad

    def test_turning_prediction_keeps_speed_and_closes_the_circle(self):
        w = 2 * np.pi  # one revolution per second
        limo = _state(PAD, vel=(0.5, 0.0, 0.0), yaw_rate=w)
        ref = tracking_reference(_state((0, 1, 0)), limo, N, DT)  # 50 * 0.02 s = 1 s
        speeds = np.hypot(ref[:, 1], ref[:, 5])
        np.testing.assert_allclose(speeds, 0.5, atol=1e-9)
        np.testing.assert_allclose(ref[-1, [0, 4]], [PAD[0], PAD[2]], atol=1e-9)


class TestLandingReference:
    def test_inside_cone_descends_at_the_commanded_rate(self):
        drone = _state((PAD[0], PAD[1] + 0.5, PAD[2]))
        ref = landing_reference(drone, _state(PAD), N, DT, descent_rate=0.3)
        assert ref[0, 2] == pytest.approx(PAD[1] + 0.5)
        assert ref[10, 2] == pytest.approx(PAD[1] + 0.5 - 0.3 * 10 * DT)
        assert ref[0, 3] == pytest.approx(-0.3)

    def test_descent_stops_just_above_the_pad(self):
        drone = _state((PAD[0], PAD[1] + 0.05, PAD[2]))
        ref = landing_reference(drone, _state(PAD), N, DT, descent_rate=0.3)
        assert ref[-1, 2] == pytest.approx(PAD[1] + 0.02)
        assert ref[-1, 3] == 0.0

    def test_outside_cone_holds_altitude_while_closing_the_gap(self):
        drone = _state((PAD[0] + 1.0, PAD[1] + 0.3, PAD[2]))
        ref = landing_reference(drone, _state(PAD), N, DT)
        np.testing.assert_allclose(ref[:, 2], PAD[1] + 0.3)
        np.testing.assert_allclose(ref[:, 3], 0.0)
        np.testing.assert_allclose(ref[:, 0], PAD[0])  # lateral reference is the pad


def test_static_reference_is_a_motionless_target():
    ref = static_reference([1.0, 2.0, 3.0], N, DT)
    np.testing.assert_allclose(ref[:, [0, 2, 4]], np.tile([1.0, 2.0, 3.0], (N + 1, 1)))
    np.testing.assert_allclose(ref[:, [1, 3, 5]], 0.0)
