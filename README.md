# Landing a Quadrotor on a Moving Ground Robot with MPC

[![tests](https://github.com/hbenuid/mpc-quadrotor-landing/actions/workflows/tests.yml/badge.svg)](https://github.com/hbenuid/mpc-quadrotor-landing/actions/workflows/tests.yml)

<p align="center">
  <img src="docs/media/landing.gif" width="520"
       alt="The quadrotor descends onto the pad on top of the moving ground robot, which drives away carrying it">
  <br>
  <sub>The drone lands on a ground robot that keeps driving and turning, then rides away on it (1.25× speed).
  Touchdown 2.8 cm from the pad's centre, with the pad moving at 0.40 m/s.</sub>
</p>

A Crazyflie quadrotor lands on a ground robot while the robot keeps driving. A model predictive controller (MPC)
running on a ground-station PC flies the drone from motion-capture data. It predicts where the robot's landing pad is
going, closes the gap at altitude, and descends only once it is above the pad. In the last test session, the drone
touched down on a pad moving at about 0.4 m/s in **15 of 15** attempts, a median **4.3 cm** from its centre.

<sub>BU ME701 team project, Spring 2026.</sub>

## System

```mermaid
flowchart LR
    OT["OptiTrack"] -->|"poses over MQTT"| EST["State<br/>estimation"]
    EST --> GUID["Landing<br/>guidance"]
    GUID -->|"1 s reference"| MPC["MPC"]
    MPC -->|"accelerations"| ATT["Roll, pitch,<br/>thrust"]
    ATT --> SAFE["Safety<br/>supervisor"]
    SAFE -->|"Crazyradio"| CF["Crazyflie"]
```

Everything between motion capture and the radio runs in one Python process on the PC, about fifty times a second.
The Crazyflie only holds the attitude it is sent. The ground robot drives on its own, and the drone sees it only
through motion capture.

### State estimation

OptiTrack streams the drone's and the pad's poses over MQTT. Velocities are finite differences of consecutive poses.
Heading comes straight from the quaternion, so it covers the full ±180° that an Euler decomposition can't. The pad's
turn rate is smoothed, since the prediction below depends on it.

### Landing guidance

The pad's next second is predicted with a constant-turn-rate model, so the drone follows a circling robot around the
curve instead of aiming at the tangent. Landing is gated by an approach cone above the pad (20° from vertical).
Outside the cone the drone holds altitude and closes the gap; inside it, the drone descends at 0.3 m/s.

<p align="center">
  <img src="docs/media/video_vs_replay.gif" width="750"
       alt="Phone video of the drone landing on the circling robot, beside a top-down replay of the same flight from its log">
  <br>
  <sub>Landing on a circling pad, whose heading turned 419° during the landing. Left: phone video. Right: the same
  flight replayed from its log, with the pad in purple, the drone holding altitude (orange) and descending (blue),
  and the cone at the drone's height (dashed). Touchdown 4.3 cm from the centre.</sub>
</p>

### Model predictive control

The MPC models the drone as a point mass plus an estimated vertical bias, which absorbs a sagging battery or an extra
marker. Every tick it solves a quadratic program over a 1 s horizon with CVXPY and OSQP, in 14 ms (median). The
solution stays within the drone's envelope: a 20° tilt, ±3 m/s² of vertical acceleration around hover, and 2 m/s
of speed. The first acceleration becomes roll, pitch and thrust, and a separate P controller turns the drone with the
pad.

<p align="center">
  <img src="docs/media/closeup_descent.gif" width="500" alt="Close-up of the drone settling onto the moving pad">
  <br>
  <sub>The final descent at 0.6× speed. Touchdown 5.2 cm from the centre.</sub>
</p>

### Touchdown and safety

Once the drone is inside the cone and within 2.5 cm of the pad's height, thrust ramps to zero over half a second. The
drone can take off again from the moving pad. A supervisor wraps every radio command and stops the motors for good if
the drone nears an arena wall or the ceiling, or its pose goes 2 s without an update.

<p align="center">
  <img src="docs/media/land_takeoff_land.gif" width="700"
       alt="Phone video and log replay of the drone landing, taking off from the moving pad, and landing again">
  <br>
  <sub>3× speed: land, take off from the moving pad, fly by keyboard, land again. ★ marks each touchdown.</sub>
</p>

The QP, the flight modes and every safety layer are written up in [docs/architecture.md](docs/architecture.md).

## Results

These results are from the last test session (April 30 2026, 17:29–17:53), which ran the code in this repository.
Reproduce them with `uv run landing-stats data/flights/2026-04-30_transition-2s`.

| Landing on the pad moving at ≈0.4 m/s | |
|---|:---:|
| Attempts that touched down | **15 / 15** |
| Distance from the pad's centre at touchdown, median (max) | **4.3 cm** (5.9 cm) |
| Landing command to touchdown, median (max) | 6.1 s (12.3 s) |
| Peak horizontal speed while landing | 1.48 m/s |
| MPC solve time, median / p95 / p99 | 14.0 / 20.6 / 23.1 ms |

| Pad driving straight: **4.5 cm** off | Pad turning: **3.6 cm** off |
|:---:|:---:|
| <img src="docs/media/straight_pad.gif" width="400" alt="The drone lands on the pad while the robot drives straight"> | <img src="docs/media/turning_pad.gif" width="400" alt="The drone lands on the pad while the robot turns"> |

<sub>Two landings, with the pad's heading changing 3° (left) and 152° (right) between the landing command and
touchdown.</sub>

Turning didn't cost accuracy. Landings where the pad turned more than 90° ended a median 4.3 cm from its centre, and
the rest 4.4 cm. The two slowest landings hovered just above the pad for 4–7 s, because the cone is only 5 cm wide
there.

<p align="center">
  <img src="docs/media/flight_overview.png" width="860"
       alt="Top-down drone and pad paths coloured by flight mode, and the drone's height above the pad over time">
  <br>
  <sub>The flight from the top GIF. The drone catches the pad at altitude (orange), descends inside the cone (blue)
  and touches down (★).</sub>
</p>

<details>
<summary><b>The earlier version, and the known limitations</b></summary>

Earlier that afternoon, the code eased from manual control into landing over 1 s rather than 2 s. In those 8
sessions ([`data/flights/2026-04-30_transition-1s`](data/flights/2026-04-30_transition-1s)), 5 of 8 landing attempts
touched down. Two of the misses were crashes with the same cause. The drone accelerated past the MPC's 2 m/s
velocity limit (peaks of 2.17 and 2.44 m/s), the QP had no feasible solution, and the fallback command cut thrust and
dropped the drone from about 1 m. The third miss's log ends mid-descent with no fault recorded. With the 2 s
transition, peak speed stayed below 1.5 m/s and all 15 attempts landed.

What is still open, from the flight logs and the tests marked `xfail`:

- **Velocity limits are hard constraints.** A measured speed just over 2 m/s makes the QP infeasible, and the
  fallback is zero thrust rather than hover. The fix is a soft velocity limit and a hover fallback.
- **The bias estimate isn't fully used.** The estimator converges, but the input cost is still centred on nominal
  hover thrust. In simulation, a large vertical bias leaves a steady altitude offset. In flight, each session's median
  hover error stayed within ±4 cm.
- **The pad's pose is never marked stale.** If the pad leaves the cameras' view mid-landing, the drone keeps chasing
  its last known position.
- **The loop runs at about 47 Hz, not 50 Hz.** The QP uses most of the 20 ms budget.

The details are in [docs/architecture.md](docs/architecture.md#known-limitations).
</details>

## Hardware

<p align="center">
  <img src="docs/media/hardware.jpg" width="720"
       alt="OptiTrack cameras on the arena truss, the Crazyflie with its markers, and the ground robot with an early landing pad">
</p>

| Part | Role |
|---|---|
| Bitcraze Crazyflie 2.1 + Crazyradio 2.0 | The quadrotor, flown in attitude mode from the PC |
| AgileX LIMO | The ground robot, carrying a marked landing pad (an early cardboard one above), driven over UDP |
| OptiTrack + MQTT broker | Motion capture over the RASTIC arena |
| Ground-station PC | The control loop, a live 3D dashboard and the robot's teleop |

Setup, MQTT topics and key bindings are in [docs/hardware-setup.md](docs/hardware-setup.md).

## Getting started

The tests, the flight logs and the tools that analyse them need no hardware.

```sh
git clone https://github.com/hbenuid/mpc-quadrotor-landing.git
cd mpc-quadrotor-landing
uv sync                                                      # Python 3.13
uv run pytest                                                # controller, guidance, safety, log tools
uv run landing-stats data/flights/2026-04-30_transition-2s   # the results table above
uv run replay-flight data/flights/2026-04-30_transition-2s/teleop_20260430_175109 \
  --start 4.4 --end 15.4 --out replay.gif                    # the replay half of the circling-pad GIF
```

<details>
<summary><b>Fly it</b></summary>

You need a Crazyflie with a Crazyradio, OptiTrack streaming poses to an MQTT broker, and optionally a LIMO carrying a
tracked pad.

```sh
export MQTT_BROKER=<broker host>   # default: the RASTIC lab broker
uv run dashboard                   # live 3D view: drone, pad, MPC plan, approach cone
uv run limo-teleop                 # drive the pad: arrow keys, C circle, F figure-8
uv run mpc-pilot                   # SPACE take off, WASD/XZ/QE move, L land on the pad, Esc stop
```

Each `mpc-pilot` session logs every control tick, event and failed solve under `logs/`, in the format described in
[docs/flight-logs.md](docs/flight-logs.md). `uv run plot-flight` turns the latest one into figures. `hw-teleop` is a
manual attitude-flight fallback with no MPC.
</details>

## Repository layout

```
mpc_landing/      the controller: MPC, guidance, yaw control, safety supervisor, OptiTrack MQTT parsing
hardware/         mpc_pilot (the flight program), dashboard, manual teleop, plot-flight, replay-flight, landing-stats
limo/             the ground robot: UDP motion server (runs on the robot), client, keyboard teleop
tests/            pytest, run in CI on every push and pull request
data/flights/     the April 30 flight logs, split by code version
docs/             architecture, hardware setup, flight-log format, media
archive/sim/      early Crazyflow-simulator prototypes (outdated, kept for reference)
```
