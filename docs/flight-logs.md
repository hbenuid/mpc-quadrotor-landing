# Flight logs

Every `mpc-pilot` session writes a timestamped directory, `logs/teleop_YYYYMMDD_HHMMSS/`
(git-ignored), containing three files. The last test session, April 30 2026, is
committed under [`data/flights`](../data/flights) so the results in the README can be
reproduced without hardware. It is split by code version:

| Directory | Sessions | Landing attempts | Code |
|---|---|---|---|
| [`2026-04-30_transition-2s`](../data/flights/2026-04-30_transition-2s) | 19 (17:29–17:53) | 15 | The code in this repository |
| [`2026-04-30_transition-1s`](../data/flights/2026-04-30_transition-1s) | 8 (17:09–17:24) | 8 | The earlier version, which eased from manual into landing over 1 s instead of 2 s |

The logs record the blend time directly: after a switch into landing, the reference
reaches the pad 1.0 s later in the first set and 2.0 s later in the second.

## Analysis tools

```bash
# Landing outcomes, touchdown accuracy and MPC solve times across a session
uv run landing-stats data/flights/2026-04-30_transition-2s

# Figures + summary.txt for one flight (PDF by default; --format png|svg)
uv run plot-flight data/flights/2026-04-30_transition-2s/teleop_20260430_174248 --format png --out-dir /tmp/plots

# Animated top-down replay of part of a flight (GIF, or PNG frames for compositing)
uv run replay-flight data/flights/2026-04-30_transition-2s/teleop_20260430_175109 --start 4.4 --end 15.4 --out replay.gif
```

`replay-flight` draws the drone and pad from above, with trails coloured by flight mode,
the approach-cone cross-section at the drone's current height, a height-above-pad gauge, and
a ★ at each touchdown. Gaps in the log, such as the time between a touchdown and the next
take-off when the control loop isn't running, are left undrawn. With `--frames-dir` it
writes numbered PNGs instead. The README's video-plus-replay GIFs were made that way and
placed beside the phone video with ffmpeg.

With no argument, `landing-stats` reads every flight under `logs/` and `plot-flight`
picks the most recent one, writing into that flight's `plots/` directory.

`plot-flight` writes:

| File | Contents |
|---|---|
| `01_position_tracking` | Reference, drone and pad position and velocity per axis |
| `02_commands` | MPC accelerations against their limits; roll, pitch and thrust commands |
| `03_disturbance_estimate` | The MPC's vertical-bias estimate $\hat d$ |
| `04_tracking_error` | Position, velocity and yaw error with RMS values |
| `05_trajectory_overview` | Top-down drone and pad paths coloured by flight mode; height above the pad |
| `summary.txt` | Duration, RMS errors, solve-time percentiles, infeasible count, touchdown |

For example, `01_position_tracking` for the flight at the top of the README:

![Reference, drone and pad position and velocity per axis](media/flight_tracking.png)

`landing-stats` splits each session into take-off→landing cycles. A cycle counts as a
landing attempt if it entered mode `L` or `L*`. Touchdown accuracy is the horizontal
distance between the drone and the pad centre in the last logged sample before the
`touchdown` event; the touchdown tick itself is not logged. A pad counts as moving if its
median horizontal speed during the attempt is above 0.1 m/s.

## `teleop.csv`: one row per control tick

| Column | Meaning |
|---|---|
| `t` | Seconds since the session's first take-off (`time.monotonic()`) |
| `px, py, pz` | Drone position from OptiTrack `rb/crazyflie` (m) |
| `vx, vy, vz` | Drone velocity, finite-differenced from consecutive poses (m/s) |
| `tx, ty, tz` | MPC reference position, first step: `ref[0, 0/2/4]` (m) |
| `ax, ay, az` | MPC commanded acceleration `u_opt[0]` (m/s²) |
| `roll, pitch` | Attitude setpoint sent to cflib (degrees) |
| `thrust` | Thrust setpoint sent to cflib (PWM, 0–65535) |
| `d_hat` | Vertical disturbance estimate (m/s²) |
| `yaw, target_yaw` | Measured and desired heading, `MQTTRigidBody.yaw` (rad) |
| `yawrate` | Yaw-rate command sent to cflib (deg/s) |
| `Qp, Qv, Qf, R` | Current tuning: `Q_diag[0]`, `Q_diag[1]`, `Qf_diag[0]`, `R_diag[0]` |
| `a_max, v_max` | Current acceleration and velocity bounds (m/s², m/s) |
| `mpc_status` | Solver status (`optimal`, `optimal_inaccurate`, `infeasible`, …) |
| `solve_time_ms` | QP solve time |
| `loop_dt_ms` | Measured control-loop period |
| `a_cmd_norm` | Norm of `u_opt[0]` |
| `vbat` | Battery voltage (V; empty until the first battery sample) |
| `e_px, e_py, e_pz` | Position error, reference − state (m) |
| `e_vx, e_vy, e_vz` | Velocity error (m/s) |
| `e_yaw` | Yaw error wrapped to ±π (rad) |
| `tvx, tvy, tvz` | MPC reference velocity, first step: `ref[0, 1/3/5]` (m/s) |
| `pad_x, pad_y, pad_z` | Landing pad position from `rb/landing` (m; empty until the pad is seen) |
| `pad_vx, pad_vy, pad_vz` | Pad velocity (m/s; empty until the pad is seen) |
| `mode` | `M` manual, `T` tracking, `L` landing inside the approach cone, `L*` landing outside it |

## `events.jsonl`: one JSON object per discrete event

Every line is `{"t": <seconds>, "kind": <kind>, ...fields}`.

| `kind` | Fields | When |
|---|---|---|
| `takeoff_start` | `hover_pwm`, `duration_s` | Thrust ramp begins |
| `takeoff_complete` | `y` | Ramp finished; altitude at that moment |
| `mode_change` | `from_mode`, `to_mode` | Any change of the `mode` column |
| `boundary_violated` | `phase` (`takeoff` or `mpc`), `pos` | `SafeCommander` stopped the motors |
| `lost_pose` | `prev_mode`, `topic` | Tracking or landing requested without a pad pose |
| `touchdown` | `y`, `pad_y`, `ramp_duration_s`, `start_thrust` | Drone within the touchdown margin, inside the cone |
| `motors_off` | `y` | Thrust ramp-down finished |
| `ready_for_takeoff` | `target` | Waiting for SPACE to fly again; manual target pinned to the current pose |

## `infeasible.jsonl`: one JSON object per non-optimal solve

Fields: `t`, `status`, `d_hat`, `x0` (the 7-element augmented initial state), `ref` (the
full `(N+1) × 6` reference), and `config` (`dt`, `horizon`, `Q_diag`, `Qf_diag`, `R_diag`,
`a_max`, `v_max`). This is enough to replay any failed solve offline. That is how the
velocity-bound infeasibility in [Known limitations](architecture.md#known-limitations)
was found.

## Battery telemetry

[`hardware/battery.py`](../hardware/battery.py) is not a file logger. It reads
`pm.vbat`, `pm.batteryLevel` and `pm.state` from the Crazyflie every 500 ms and republishes
them on MQTT topic `cf/battery`, which both the dashboard and the CSV `vbat` column use.
