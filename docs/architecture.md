# Architecture

How a pose measured by the motion-capture system becomes a thrust command on the
Crazyflie, and how the landing behaviour is built on top of a single position MPC.

- [Control pipeline](#control-pipeline)
- [Flight modes](#flight-modes)
- [Model predictive controller](#model-predictive-controller)
- [Guidance: what the MPC tracks](#guidance-what-the-mpc-tracks)
- [From acceleration to attitude commands](#from-acceleration-to-attitude-commands)
- [Safety layers](#safety-layers)
- [Coordinate frames](#coordinate-frames)
- [Known limitations](#known-limitations)

## Control pipeline

```mermaid
flowchart LR
    subgraph arena["Motion-capture arena"]
        CF["Crazyflie 2.1"]
        LIMO["AgileX LIMO<br/>+ landing pad"]
    end
    OT["OptiTrack / Motive"]
    BROKER[("MQTT broker")]
    subgraph pc["Ground-station PC — hardware/mpc_pilot.py, 50 Hz"]
        TRK["RigidBodyTracker<br/>pose → velocity, yaw rate"]
        GUID["Guidance<br/>CTRV pad prediction,<br/>approach cone"]
        MPC["MPC<br/>CVXPY + OSQP"]
        MAP["accel → roll, pitch, thrust"]
        YAW["yaw P-controller"]
        SAFE["SafeCommander<br/>arena + stale-pose guard"]
    end

    CF -. markers .-> OT
    LIMO -. markers .-> OT
    OT -->|"rb/crazyflie, rb/landing"| BROKER
    BROKER --> TRK --> GUID --> MPC --> MAP --> SAFE
    TRK --> YAW --> SAFE
    SAFE -->|"Crazyradio 2.0"| CF
```

1. **Pose in.** OptiTrack Motive streams each rigid body as JSON (`pos`, quaternion `rot`,
   `metadata.motive_timestamp`) to an MQTT broker: `rb/crazyflie` for the drone and
   `rb/landing` for the pad on the LIMO.
   [`mpc_landing/mqtt/parser.py`](../mpc_landing/mqtt/parser.py) turns each message into an
   `MQTTRigidBody` and finite-differences consecutive samples into velocity and an
   EMA-filtered yaw rate.
2. **Reference.** [`mpc_landing/guidance.py`](../mpc_landing/guidance.py) builds the
   `(N+1) × 6` position/velocity reference the MPC tracks over its horizon (see
   [Guidance](#guidance-what-the-mpc-tracks)).
3. **Optimise.** [`mpc_landing/mpc.py`](../mpc_landing/mpc.py) solves a quadratic program
   for the next second of accelerations and applies the first one.
4. **Actuate.** The world-frame acceleration becomes a roll/pitch/thrust setpoint, the yaw
   controller adds a yaw-rate command, and everything goes through `SafeCommander` to
   cflib's `send_setpoint(roll, pitch, yawrate, thrust)` over the Crazyradio.
5. **Telemetry out.** Every fifth tick the pilot publishes the current target, the MPC's
   planned trajectory, the reference and the approach cone (`mpc/*` topics), which
   [`hardware/dashboard.py`](../hardware/dashboard.py) draws live in 3D. Every tick is also
   written to a [flight log](flight-logs.md).

## Flight modes

`mpc_pilot.py` is a small state machine. Every mode uses the same MPC; only the reference
changes.

```mermaid
stateDiagram-v2
    direction LR
    [*] --> Manual: SPACE (thrust ramp take-off)
    Manual --> Tracking: T
    Manual --> Landing: L
    Tracking --> Landing: L
    Landing --> Tracking: T
    Tracking --> Manual: T
    Landing --> Manual: L
    state Landing {
        direction LR
        Hold: L* — outside cone,<br/>hold altitude
        Descend: L — inside cone,<br/>descend 0.3 m/s
        Hold --> Descend: enters cone
        Descend --> Hold: leaves cone
    }
    Landing --> Touchdown: within 2.5 cm of pad,<br/>inside cone
    Touchdown --> [*]: thrust ramps to 0 over 0.5 s,<br/>SPACE to fly again
```

| Mode | Log code | Reference |
|---|---|---|
| Manual | `M` | Static setpoint moved with WASD (horizontal), Z/X (altitude), Q/E (yaw) |
| Tracking | `T` | Pad's predicted path, 0.5 m above the pad |
| Landing, outside the approach cone | `L*` | Pad's predicted path at the drone's current altitude |
| Landing, inside the approach cone | `L` | Pad's predicted path, descending at 0.3 m/s |

Switching from manual into tracking or landing blends the old setpoint into the new
reference over 2 s, so the drone doesn't jump toward a pad that may be metres away.
Leaving tracking (`T`) or landing inside the cone (`L`) pins the manual setpoint where the
reference was, so the drone doesn't snap back to an old target. (Leaving from `L*` doesn't
yet; see [Known limitations](#known-limitations).)

## Model predictive controller

[`mpc_landing/mpc.py`](../mpc_landing/mpc.py) treats the drone as a 3-D double integrator,
with one extra state for an unknown vertical acceleration bias:

$$
x = [\,p_x,\ v_x,\ p_y,\ v_y,\ p_z,\ v_z,\ d\,], \qquad u = [\,a_x,\ a_y,\ a_z\,]
$$

Each horizontal axis integrates its acceleration exactly over $\Delta t = 20$ ms
($p^+ = p + v\Delta t + \tfrac12 a\Delta t^2$, $v^+ = v + a\Delta t$). The vertical axis sees
$a_y - g + d$, and $d$ is modelled as constant. With $N = 50$ steps (a 1 s horizon) it solves

$$
\min_{u_0,\dots,u_{N-1}} \sum_{k=0}^{N-1}\Big(\lVert x_k - r_k\rVert_Q^2 + \lVert u_k - u_{\text{eq}}\rVert_R^2\Big)
+ \lVert x_N - r_N\rVert_{Q_f}^2, \qquad u_{\text{eq}} = [0,\ g,\ 0]
$$

subject to the dynamics and

| Constraint | Value | Where it comes from |
|---|---|---|
| $\lvert a_x\rvert, \lvert a_z\rvert \le a_{\max}$ | $g\tan 20^\circ \approx 3.57$ m/s² | The roll/pitch clip applied after the MPC, so it never plans a tilt it can't get |
| $\lvert a_y - g\rvert \le 3.0$ m/s² | | Thrust headroom around hover (45 000 → 60 000 PWM cap) |
| $\lvert v_x\rvert, \lvert v_y\rvert, \lvert v_z\rvert \le 2.0$ m/s | | Arena size |

Weights as flown: $Q = \operatorname{diag}(10, 1.75, 10, 1, 10, 1.75)$,
$Q_f = \operatorname{diag}(200, 20, 100, 10, 100, 10)$, $R = \operatorname{diag}(0.75, 1, 0.75)$,
with zero weight on $d$. The pilot can retune $Q$, $Q_f$, $R$, $a_{\max}$ and $v_{\max}$ in
flight (keys 1–6 select, `=`/`-` adjust). The controller is rebuilt with the new weights
and keeps its disturbance estimate.

**Disturbance estimate.** After each solve the MPC stores its prediction of the next
vertical velocity. On the next tick the prediction error drives a simple update,
$\hat d \leftarrow \hat d + 0.2\,(v_y^{\text{meas}} - v_y^{\text{pred}})/\Delta t$, and
$\hat d$ enters the next QP as the initial value of $d$. This absorbs a sagging battery or
an extra marker without hand-tuning the hover thrust. In the April 30 flights
$\hat d$ settled between −0.3 and −0.9 m/s², while the median hover altitude error of
each session stayed within ±4 cm.

**Solver.** The problem is built once as a parametrised CVXPY problem; each tick only
updates the initial state and the reference, then warm-starts OSQP. Over the 9 234 logged
control ticks of the current-version flights (April 30, from 17:29) the solve took 14.0 ms
(median), 20.6 ms (p95) and 23.1 ms (p99).

## Guidance: what the MPC tracks

[`mpc_landing/guidance.py`](../mpc_landing/guidance.py) turns the pad's current state into
a reference over the whole horizon, so the MPC plans for where the pad is going, not
where it is now.

- **Predicting the pad: constant turn rate and velocity (CTRV).** The pad's horizontal
  position is propagated with its current velocity rotating at its measured yaw rate
  $\omega$, which has a closed form:
  $\Delta x = \tfrac{\sin\omega t}{\omega} v_x + \tfrac{1-\cos\omega t}{\omega} v_z$,
  $\Delta z = -\tfrac{1-\cos\omega t}{\omega} v_x + \tfrac{\sin\omega t}{\omega} v_z$.
  Below $|\omega| = 10^{-3}$ rad/s it falls back to a straight line. This matters because
  the LIMO's test patterns are circles and figure-eights: a straight-line prediction
  aims at the tangent, while CTRV follows the curve.
- **Tracking** holds 0.5 m above the predicted pad position, with the pad's predicted
  velocity as the velocity reference.
- **Landing** uses an *approach cone*: a frustum with a 5 cm radius at the pad, opening
  upward at 20°. Inside the cone the altitude reference descends at 0.3 m/s to 2 cm above
  the pad. Outside it the altitude is held, so the MPC closes the horizontal gap before
  committing to the descent. That gating is what keeps the drone from landing on the edge
  of a pad that is driving away.
- **Touchdown.** Once the drone is inside the cone and within 2.5 cm of the pad's height,
  the pilot stops running the MPC, ramps thrust from its last value to zero over 0.5 s,
  and stops the motors. It then waits for SPACE to take off again.

Yaw is controlled separately: [`mpc_landing/yaw_controller.py`](../mpc_landing/yaw_controller.py)
is a P controller ($k_p = 3$ s⁻¹, ±90°/s) with the pad's yaw rate as feed-forward, so the
drone turns with the LIMO.

## From acceleration to attitude commands

cflib takes attitude, not acceleration. `mpc_accel_to_cflib_setpoint()` in
[`hardware/mpc_pilot.py`](../hardware/mpc_pilot.py) rotates the world-frame horizontal
acceleration into the body frame using the measured yaw $\psi$, then uses the small-angle
relation $\theta \approx a/g$:

$$
a_{\text{fwd}} = a_x\cos\psi - a_z\sin\psi,\quad a_{\text{right}} = a_x\sin\psi + a_z\cos\psi
$$

$$
\text{pitch} = \tfrac{180}{\pi}\,a_{\text{fwd}}/g,\quad \text{roll} = \tfrac{180}{\pi}\,a_{\text{right}}/g\quad(\text{both clipped to } \pm 20^\circ),\qquad
\text{thrust} = 45\,000 \cdot a_y / g \ \ (\text{clipped to } [0, 60\,000]\ \text{PWM})
$$

The hover PWM (45 000) is a measured value for a full battery. The disturbance estimate
covers the drift from there, so there is no Newton-to-PWM calibration.

## Safety layers

| Layer | What it does |
|---|---|
| [`SafeCommander`](../mpc_landing/supervisor.py) | Drop-in wrapper around `cf.commander` with its own MQTT subscription. Once the drone is above 0.3 m it latches a motor stop if the drone comes within 30 cm of an arena wall or 20 cm of the ceiling, or if no pose arrives for 2 s. After that every later setpoint becomes a stop. If the broker is unreachable it warns and passes commands through unsupervised. |
| Take-off ramp | Thrust ramps linearly to hover over 1.5 s (or until the drone is airborne) before the MPC takes over. |
| Tilt and thrust clips | Roll and pitch are clipped to ±20° and thrust to 60 000 PWM, whatever the MPC asks for. |
| Pad-pose check | Tracking and landing only engage once an `rb/landing` pose has arrived. If none is available the pilot stays in (or drops back to) manual and logs a `lost_pose` event. |
| Touchdown ramp | Motors are cut by a 0.5 s ramp, not instantly, so the drone settles onto the pad. |

[`hardware/teleop.py`](../hardware/teleop.py) is kept deliberately minimal: manual attitude
flight through `SafeCommander` with no MPC, MQTT publishing or logging. It is the "just fly
the drone" fallback when something else is broken. New features go into `mpc_pilot.py`.

## Coordinate frames

| | Forward | Up | Lateral |
|---|---|---|---|
| OptiTrack / Motive | X | Y | Z (right) |
| MPC state `[px, py, pz]` | px | py | pz |
| Crazyflow simulator (archived) | X | Z | Y |

The MPC uses OptiTrack's axes directly, so no axis swap is needed on hardware.

**Yaw.** `MQTTRigidBody.euler` is scipy's intrinsic-XYZ decomposition, kept for parity
with Motive's display: `euler[0]` is roll about X, `euler[1]` yaw about Y (CCW-positive
seen from above), `euler[2]` pitch about Z. The middle angle of that decomposition is
clamped to ±90°, so anything that needs heading (the body-frame rotation above, the yaw
controller) uses `MQTTRigidBody.yaw` instead. It is computed straight from the quaternion
with `atan2` and covers the full ±180°. cflib's yaw rate is clockwise-positive, so the yaw
controller flips the sign.

## Known limitations

These come from the April 30 flight logs in [`data/flights`](../data/flights) and from
the tests marked `xfail` in [`tests/test_mpc.py`](../tests/test_mpc.py).

- **Hard velocity limits can make the QP infeasible, and the fallback is zero thrust.**
  The velocity bounds are hard constraints on every predicted state, and one step can
  change velocity by only $a_{\max}\Delta t \approx 0.07$ m/s. When the *measured*
  horizontal speed exceeds $v_{\max} + 0.07$ m/s (2.10 and 2.27 m/s in the logs), no
  input sequence satisfies them. `compute()` then returns zero acceleration, which the
  attitude mapping turns into zero thrust. Both crashes on April 30 happened this way:
  the drone dropped from about 1 m. Both were in the earlier version, which eased into
  landing over 1 s
  ([`data/flights/2026-04-30_transition-1s`](../data/flights/2026-04-30_transition-1s)).
  The same failure caused 4 of the 6 misses in the April 29 flights (47 landing attempts,
  not included here). With the current 2 s transition, peak horizontal speed during
  landing stayed below 1.5 m/s in all 15 attempts, so the bound was never reached; the
  failure mode is still there, though. The fix: make the velocity bounds soft (a penalised
  slack variable) and fall back to hover thrust rather than zero.
- **A constant vertical bias still leaves some steady-state error.** The estimator
  converges to the true bias, but the input cost is centred on the nominal hover input
  $a_y = g$ rather than $g - \hat d$. The optimiser therefore trades altitude error against
  "extra" thrust. In a simulated closed loop with a −1 m/s² bias the drone settles 0.38 m
  low; centring $u_{\text{eq}}$ on $g - \hat d$ (a parameter updated each tick) removes the
  offset completely. On hardware the median hover error stayed within ±4 cm, but this is
  the next fix.
- **Slow touchdowns near the pad.** The approach cone narrows to a 5 cm radius at the pad,
  so near touchdown a few centimetres of lateral error flips the mode between `L` and `L*`
  and the drone hovers 2–4 cm above the pad. In the flight shown at the top of the README this
  lasted about 7 s. The median time from landing command to touchdown is 6 s; the slowest was
  12 s.
- **Loop rate.** The target is 50 Hz, but the median loop period was 21.2 ms (about 47 Hz):
  with a 1 s horizon the QP takes most of the 20 ms budget.
- **The pad pose is never marked stale.** The pilot keeps the last `rb/landing` message
  indefinitely, so if the pad drops out of view mid-landing the drone keeps chasing its
  last known position and velocity. `SafeCommander` only watches the drone's own pose.
- **Leaving landing from `L*`** doesn't pin the manual setpoint (the check in
  `mpc_pilot.py` lists only `T` and `L`), so the drone heads back to the previous manual
  target.
- **Finite-difference velocities** from OptiTrack are noisy and unfiltered apart from yaw
  rate. They feed the MPC's initial state and the pad prediction directly.
