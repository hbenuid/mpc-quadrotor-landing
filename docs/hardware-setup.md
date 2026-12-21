# Hardware setup

![OptiTrack cameras, Crazyflie with markers, LIMO with an early cardboard landing pad](media/hardware.jpg)

## Components

| Part | Role |
|---|---|
| Bitcraze Crazyflie 2.1 | The quadrotor, with reflective markers (the antenna bump marks the front). Flown in attitude mode: roll, pitch, yaw rate, thrust. |
| Crazyradio 2.0 (USB) | Radio link from the PC to the Crazyflie through cflib |
| OptiTrack cameras + Motive | Motion capture for the drone and the pad |
| MQTT broker | Carries the Motive poses to the PC and the pilot's telemetry to the dashboard |
| AgileX LIMO | Ground robot carrying the landing pad, which has its own markers (see [`limo/README.md`](../limo/README.md)) |
| Ground-station PC | Runs the 50 Hz pilot loop, the dashboard and the LIMO teleop |

## Arena

The safety supervisor uses the RASTIC arena bounds in
[`mpc_landing/boundary.py`](../mpc_landing/boundary.py): X −4.5 to 3.0 m, Y (up) 0 to 2.5 m,
Z −2.0 to 3.0 m, with 0.3 m margins at the walls and 0.2 m at the ceiling. Edit
`ARENA_BOUNDS` and `THRESHOLDS` for another space.

## MQTT topics

| Topic | Publisher | Contents |
|---|---|---|
| `rb/crazyflie` | Motive | Drone pose: `{"pos": [x, y, z], "rot": [qx, qy, qz, qw], "metadata": {"motive_timestamp": ...}}` |
| `rb/landing` | Motive | Landing pad pose, same format |
| `rb/limo<ID>` | Motive | Bare LIMO pose (only before the pad is mounted) |
| `cf/battery` | `mpc-pilot` | `vbat`, `batteryLevel`, `state` |
| `mpc/target`, `mpc/reference`, `mpc/trajectory`, `mpc/cone` | `mpc-pilot` | Current target, reference and planned trajectory over the horizon, approach cone; drawn by `dashboard` |

## Configuration

| Setting | Where | Default |
|---|---|---|
| MQTT broker / port | `MQTT_BROKER`, `MQTT_PORT` environment variables ([`mpc_landing/config.py`](../mpc_landing/config.py)) | `rasticvm.internal:1883` |
| Crazyflie radio URI (`hw-teleop`) | `CFLIB_URI` environment variable | `radio://0/80/2M/E7E7E7E7E7` |
| Crazyflie radio URI (`mpc-pilot`) | Scans and uses the first Crazyflie it finds | |
| Hover thrust | `HOVER_PWM` in [`hardware/mpc_pilot.py`](../hardware/mpc_pilot.py) | 45 000 (full battery) |
| Tilt limit | `MAX_TILT_DEG` in `mpc_pilot.py` (and the matching constant in `plot_flight.py`) | 20° |
| Touchdown margin | `TOUCHDOWN_MARGIN` in `mpc_pilot.py` | 2.5 cm above the pad |
| LIMO IP addresses | [`limo/registry.py`](../limo/registry.py) | Lab-network addresses |

## Running a flight

1. Start Motive streaming to the broker so the drone and pad poses arrive on
   `rb/crazyflie` and `rb/landing`.
2. On the LIMO, start the UDP motion server (see [`limo/README.md`](../limo/README.md)).
3. On the PC:

   ```bash
   uv run dashboard          # optional: live 3D view of drone, pad, plan and cone
   uv run limo-teleop        # drive the pad: arrows, C = circle, F = figure-8
   uv run mpc-pilot          # fly the drone
   ```

4. In `mpc-pilot`: **SPACE** to take off, fly with the keys below, **L** to land on the
   pad, **Esc** to stop the motors and quit. After a touchdown, SPACE takes off again in
   the same session and log.

| Key | `mpc-pilot` |
|---|---|
| SPACE | Take off (and take off again after a landing) |
| W / S, A / D | Move the setpoint forward/back, left/right (0.5 m/s while held) |
| X / Z | Raise / lower the setpoint (0.3–2.0 m) |
| Q / E | Rotate the target heading left / right |
| T | Toggle tracking: hold 0.5 m above the pad |
| L | Toggle autonomous landing on the pad |
| 1–6, `=` / `-` | Select and adjust an MPC weight or limit in flight: Q position, Q velocity, Q terminal, R, a_max, v_max |
| Esc | Stop motors and quit |

`hw-teleop` is the manual fallback: W/S and A/D tilt ±15°, Q/E yaw, 1/2/3 select
disarm/arm/hover thrust, SPACE and Shift trim thrust in hover, Esc stops.
