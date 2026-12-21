import numpy as np
import pytest

from mpc_landing import MPCConfig, MPCController, static_reference

G = 9.81


def _hover_state(x=0.0, y=1.0, z=0.0):
    return np.array([x, 0.0, y, 0.0, z, 0.0])


@pytest.fixture(scope="module")
def mpc():
    return MPCController(MPCConfig())


def test_hover_at_target_commands_gravity_compensation(mpc):
    cfg = mpc.cfg
    u = mpc.compute(_hover_state(), static_reference([0.0, 1.0, 0.0], cfg.horizon, cfg.dt))
    assert mpc.last_status == "optimal"
    np.testing.assert_allclose(u, [0.0, G, 0.0], atol=1e-2)


def test_large_step_respects_input_and_velocity_limits():
    mpc = MPCController(MPCConfig())
    cfg = mpc.cfg
    u = mpc.compute(_hover_state(), static_reference([5.0, 2.0, -5.0], cfg.horizon, cfg.dt))
    assert mpc.last_status in ("optimal", "optimal_inaccurate")

    # Accelerates toward the target...
    assert u[0] > 0 and u[1] > G and u[2] < 0
    # ...without exceeding the tilt- and thrust-derived acceleration limits.
    inputs = mpc.get_planned_inputs()
    tol = 1e-3
    assert np.all(np.abs(inputs[:, [0, 2]]) <= cfg.a_max + tol)
    assert np.all(np.abs(inputs[:, 1] - G) <= cfg.a_vert_max + tol)
    velocities = mpc.get_planned_trajectory()[:, [1, 3, 5]]
    assert np.all(np.abs(velocities) <= cfg.v_max + tol)


def _hover_with_vertical_bias(true_bias, seconds=5.0):
    """Closed loop on a double-integrator plant with an unmodelled vertical bias."""
    mpc = MPCController(MPCConfig())
    cfg = mpc.cfg
    ref = static_reference([0.0, 1.0, 0.0], cfg.horizon, cfg.dt)
    x = _hover_state()
    for _ in range(int(seconds / cfg.dt)):
        u = mpc.compute(x, ref)
        accel = np.array(u) + np.array([0.0, true_bias - G, 0.0])
        for axis in range(3):
            p, v = 2 * axis, 2 * axis + 1
            x[p] += x[v] * cfg.dt + 0.5 * accel[axis] * cfg.dt**2
            x[v] += accel[axis] * cfg.dt
    return mpc, x


def test_disturbance_estimator_converges_to_the_true_bias():
    # e.g. a heavier-than-modelled drone or a sagging battery
    mpc, _ = _hover_with_vertical_bias(-1.0)
    assert mpc.disturbance == pytest.approx(-1.0, abs=0.05)


@pytest.mark.xfail(
    strict=True,
    reason=(
        "Known limitation: the input cost is centred on the nominal hover input "
        "(ay = g) rather than g - d_hat, so the optimiser trades altitude error "
        "against thrust effort and a constant bias leaves a steady-state offset "
        "(0.38 m for 1 m/s^2 in this model). See docs/architecture.md."
    ),
)
def test_steady_state_altitude_error_is_removed():
    _, x = _hover_with_vertical_bias(-1.0)
    assert x[2] == pytest.approx(1.0, abs=0.01)


@pytest.mark.xfail(
    strict=True,
    reason=(
        "Known limitation: velocity bounds are hard constraints, so a measured speed "
        "above v_max + a_max*dt makes the QP infeasible and compute() falls back to "
        "zero acceleration (zero thrust). See docs/architecture.md."
    ),
)
def test_overspeed_initial_state_still_yields_a_hover_safe_command():
    mpc = MPCController(MPCConfig())
    cfg = mpc.cfg
    x0 = np.array([0.0, cfg.v_max + 0.2, 1.0, 0.0, 0.0, 0.0])
    u = mpc.compute(x0, static_reference([0.0, 1.0, 0.0], cfg.horizon, cfg.dt))
    assert u[1] == pytest.approx(G, abs=G * 0.5)
