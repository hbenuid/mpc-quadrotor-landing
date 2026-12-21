# Archive

Code kept for reference. It is **not maintained** and not part of the uv workspace, so
`uv sync` doesn't install it.

## `sim/`: Crazyflow simulation (outdated)

The first version of the controller was developed in the
[Crazyflow](https://github.com/utiasDSL/crazyflow) simulator before moving to hardware.
These scripts were not kept in step with later changes to `mpc_landing/`: the
approach-cone landing gate, the CTRV pad prediction and the mode transitions all came
later. Treat them as a record of the development path, not as a model of the current
controller. The hardware flow in [`hardware/mpc_pilot.py`](../hardware/mpc_pilot.py) is
the source of truth.

| Script | What it did |
|---|---|
| `mpc_controller.py` | Closed-loop MPC in simulation: hover, tracking, landing |
| `mpc_controller_ground.py` | The same, with a physics-based ground vehicle as the target |
| `mpc_gui.py` | PyVista GUI: drag a target sphere and watch the MPC plan |
| `simu_mpc_teleop_landing.py` | Simulated version of the `mpc-pilot` flow |
| `teleop.py` | Keyboard attitude flight in the simulator |

To try them, add `"archive/sim"` to `[tool.uv.workspace].members` and `"sim"` to the root
project's dependencies in [`pyproject.toml`](../pyproject.toml), run `uv sync` (this pulls
Crazyflow and its JAX/MuJoCo stack from GitHub), and run a script with
`uv run python archive/sim/<script>.py`.

### Simulator vs. hardware interface

| | Crazyflow simulator | Crazyflie hardware (cflib) |
|---|---|---|
| Command | `sim.attitude_control([roll, pitch, yaw, thrust])` | `cf.commander.send_setpoint(roll, pitch, yawrate, thrust)` |
| Attitude units | Radians | Degrees |
| Yaw | Absolute angle (rad) | Rate (deg/s) |
| Thrust | Newtons | PWM (0–65535) |
| State source | Perfect physics, no noise or latency | OptiTrack over MQTT: finite-difference velocity, network latency |
| Axes | X forward, Z up, Y lateral (`cf_to_mpc_state()` swaps Y/Z) | Same axes as the MPC |

The Crazyflie model in Crazyflow is drawn rotated 90° from cflib's convention. The
attitude controller itself uses the standard convention, so the MPC's acceleration-to-
attitude mapping needs no swap. The human-in-the-loop `teleop.py`, however, swaps roll and
pitch so the keys match what the pilot sees on screen.
