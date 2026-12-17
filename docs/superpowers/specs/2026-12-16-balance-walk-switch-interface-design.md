# BALANCE/WALK mode switch — interface design

> Historical design. The manual STAND ↔ BALANCE ↔ WALK service and current operating instructions are in the [README](../../../README.md#wf_tron1a-manual-mode-selection).

Status: implemented in `WheelfootController` (WF_TRON1A), tuned and validated
in the mujoco sim for the "held upright, then released" scenario (no
floor-recovery): entering `BALANCE` from a clean, near-upright, near-still
start settles to a small steady pitch offset (~1.2°) with the wheels
essentially stationary and near-zero holding torque, held stably across runs
of 15-60s wall-clock.

## Locked stance for BALANCE

`BALANCE` locks abad/hip/knee at `initJointAngles_`, same as `default_joint_angle`
in `params.yaml` — all zero for WF_TRON1A. `onUpdate()` already special-cases
indices 1 and 5 (`abad_R`/`knee_R` in isaaclab joint order, despite the existing
code comment calling them "hip pose") to `∓0.9` rad *only while in `STAND`*, as a
get-up-off-the-floor hack; `BALANCE` resets them to `0`, same as `WALK` already did.

Checked the actual leg geometry (`tron1-robot-description`'s `xacro/const.xacro`)
to confirm zero is a reasonable locked stance, not just "whatever happened to be
in the yaml": at `hip=knee=0`, the thigh segment (hip→knee, ≈0.300m) tilts ~30°
back of vertical and the shank segment (knee→wheel axle, ≈0.300m) tilts ~30°
forward of vertical — equal and opposite, so they cancel horizontally and the
wheel axle sits directly under the abad joint (~0.52m below it), not offset
fore/aft. That's the property you want from a locked balance stance: no built-in
lean for the controller to fight. Zero also isn't pinned against either joint's
limit (`hip: -58°..80°`, `knee: -50°..78°`), so there's torque headroom either way.
Not independently verified against the full whole-body (mass-weighted) CoM — only
against the skeleton geometry — but close enough not to need a different stance.

## Balance control law

Direct torque (effort) control on the wheels from full-state LQR feedback,
legs locked at `initJointAngles_` via position PD:

```
u_combined = kp_pitch * pitch + kd_pitch * pitch_rate
           + kp_pos * wheel_pos_error + kd_pos * wheel_vel
tau_each = clamp(u_combined / 2, ±wheelJointTorqueLimit_)
```

- All four terms carry the **same sign**. This isn't a PD-style "subtract the
  error" law — it's `u = -Kx` for the fully-coupled cart+pendulum state, and
  the LQR solve is what fixes the actual signs/magnitudes. An earlier
  velocity-mode PD attempt (commanding `velocity`, relying on the wheel's own
  `kd`-driven inner velocity loop) added a destabilizing lag on top of the
  pitch dynamics that diverged under every gain tried; commanding `effort`
  directly (bypassing the inner velocity loop, `kp=kd=0` on the wheel joints)
  removes that lag.
- `pitch`/`pitch_rate`: same IMU math as `computeObservation()`, factored
  into `computeBasePitchAndRate()`.
- `wheel_pos_error`/`wheel_vel`: average of the two wheels' joint position
  (relative to `balanceEnteredWheelPosL_/R_`, reset on entering `BALANCE`)
  and velocity.
- Both wheels get the same `tau_each` (no yaw term) — `BALANCE` only corrects
  fore-aft tilt, not turning in place.
- Known limitation: the two wheels are side-by-side, so this only corrects
  pitch. Roll/lateral tipping is unhandled, resting entirely on stance width.

### Gain derivation

`kp_pitch`/`kd_pitch`/`kp_pos`/`kd_pos` come from LQR on a linearized planar
wheeled-inverted-pendulum model (state `[x, xdot, theta, thetadot]`, input =
combined wheel torque), with mass/CoM/inertia taken directly from the actual
simulated model (`tron1-mujoco-sim/.../WF_TRON1A/xml/robot.xml`), not
hand-transcribed xacro constants — cross-checked and found to agree with an
earlier xacro-based derivation to within rounding. Key numbers: body mass
(excluding wheels) 20.1 kg, body CoM 0.488 m above the wheel axle (trim angle
~2.6°, small), body inertia about its own CoM 0.953 kg·m² (pitch axis),
combined wheel mass 2.16 kg, combined wheel spin inertia 0.0195 kg·m².
Open-loop instability rate ω≈7.66 rad/s (τ≈0.13s e-folding time).
`scipy.linalg.solve_continuous_are` with `Q=diag(x=1, xdot=1, theta=1000,
thetadot=20), R=1` gives the gains in `params.yaml`.

### The real bug: leg compliance, not the wheel control law

Every earlier attempt — ad-hoc PD, several LQR weightings — diverged within
the first ~0.2-0.3s after entering `BALANCE`, regardless of gains, *and*
`base_z` dropped sharply during that same window (e.g. 0.92m → 0.75m in 0.3s
for a lean of only ~10°; pendulum geometry alone predicts well under 1cm of
height change for that lean). The legs were buckling under the wheels'
corrective torque: `STAND`/`BALANCE` were holding the locked legs at the same
`stiffness`/`damping` (`42`/`2.5`) that `WALK`'s RL policy uses for its action
clamp, and that gain is far too soft to hold ~20kg rigid through the bent-knee
linkage once real reaction torque is applied. That sag fed the wheel-balance
law a disturbance the rigid-pendulum LQR model never accounted for — no
amount of wheel-gain tuning could fix a problem that was actually in the legs.

Fix: a separate, much stiffer leg-lock gain
(`ControllerCfg.balance_mode.leg_stiffness`/`leg_damping`, `150`/`10`) used
only by `STAND`'s ramp and `BALANCE`'s leg-lock branch, leaving
`ControllerCfg.control.stiffness`/`damping` (`42`/`2.5`) untouched for
`WALK`'s RL-policy action-clamp formula, which was already validated and
shouldn't be perturbed by a `BALANCE`-only fix. With the stiffer leg lock,
the same LQR wheel gains that previously diverged settle cleanly.

## Fall detection (IMU-based, gates the admission timer)

`min_balance_duration` used to be a pure timer: time since entering `BALANCE`,
with no check that the robot was actually upright for that time. Fixed by
`isFallen(pitch, roll)`, checked every `BALANCE` cycle against
`ControllerCfg.balance_mode.fall_pitch_deg`/`fall_roll_deg` (both default
25°, both computed from the same IMU quaternion `computeBasePitchAndRate()`
already reads — pitch via the existing path, roll newly exposed as its third
output). Any cycle where either threshold is exceeded resets
`balanceEnteredLoopCount_` to the current loop, so `processModeRequest()`'s
existing `elapsed = (loopCount_ - balanceEnteredLoopCount_) / loopFrequency_`
now measures *time since the last fall*, not time since mode entry — a fall
anywhere in the hold window pushes the clock back to zero instead of letting
`WALK` through on a stale timer. No separate code path or reason code needed:
the existing "Balance held for X.Xs, need 5.0s" rejection message already
says the right thing when X is small because of a fall, not just because not
enough time has passed yet.

Roll is included, not just pitch, because the known limitation above (two
side-by-side wheels can't correct roll) means an undetected roll-axis
tip-over was the actual risk of a timer-only gate — pitch could look fine
while the robot tips sideways.

Logged alongside the existing `BALANCE` telemetry line (`pitch`/`roll`/
`rate`/`posErr`/`vel`/`tau_each`/`fallen`).

## Tuning evaluation criterion (not a shipped requirement)

Distinct from the service's admission rule, which now does have a real
IMU-based fall check (above) in addition to the timer. This section is only
the bar used while tuning `balance_mode`'s gains in sim, to decide "good
enough" vs. "keep adjusting":

- `|pitch|` stays under ~8° continuously once settled (a few seconds after
  entering `BALANCE`).
- No trip into a clearly-fallen state (`|pitch|` blowing past ~25°, or
  oscillation visibly growing instead of damping).
- Wheel position drift (the whole point of the `kp_pos`/`kd_pos` terms) stays
  within roughly ±0.3m over a ~15s observation window.

`handleBalanceMode()` logs `pitch`/`rate`/`posErr`/`vel`/`tau_each` at ~25Hz
while in `BALANCE`, read from the launch's stdout during tuning — no new
topic or tooling needed for this.

## Why

`WheelfootController` (`robot_controllers/src/WheelfootController.cpp`) today only
has an open-loop timed ramp in `handleStandMode()`: it interpolates joint positions
from the current pose to `initJointAngles_` over `standDuration_` seconds, then
*always* auto-promotes to `handleWalkMode()` (the RL policy) once the ramp finishes.
There is no check that the robot is actually stable, and no way to go back.

We want:
- A real closed-loop standing behavior that keeps the robot upright (legs locked,
  wheels actively correct for tilt) instead of a blind timed ramp.
- The ability to request a switch between that standing behavior and the RL
  locomotion policy at any time, not just once at startup.
- The switch into RL locomotion to only succeed once the robot has proven itself
  stable for a minimum duration, so the policy never takes over from a wobbly start.

## Non-goals (for this doc)

- The actual control law that keeps the robot balanced on its wheels (pitch/pitch-rate
  feedback → wheel velocity or torque). That is the next design conversation.
- Lateral (roll) balance. The two wheels are side-by-side (`wheel_L_Joint`,
  `wheel_R_Joint`); wheel rolling only corrects fore-aft (pitch) tilt. Roll is
  passively handled by stance width for now.
- Any change to `PointfootController` (point-foot, no wheels — this state machine
  is specific to `WheelfootController`).

## Three-state model

`mode_` becomes a 3-value enum instead of today's `STAND`/`WALK`:

| State | What it does | How you enter it |
|---|---|---|
| `STAND` | Today's existing behavior: one-shot, open-loop timed interpolation from current pose to `initJointAngles_` (`handleStandMode()`'s ramp). Purely a bootstrap transient — nothing calls into it from the outside. | Automatically, once per controller activation (`onStart()`), same as today. |
| `BALANCE` | New: legs (abad/hip/knee) locked at `initJointAngles_`, wheels actively driven by a feedback law on body pitch to keep the robot upright. Runs continuously, not just once. | Automatically when the `STAND` ramp finishes (`standPercent_ >= 1`). Also entered from `WALK` when the service below is called with `data == false`. |
| `WALK` | Today's existing RL policy (`handleWalkMode()`), unchanged. | Only via the service below, and only when allowed (see gate rule). |

Log one line on every transition, at `RCLCPP_INFO`, in the same style already used
elsewhere in this file, e.g.:

```
mode changed: STAND -> BALANCE
mode changed: BALANCE -> WALK
mode changed: WALK -> BALANCE
```

## Service: request a mode change

- Type: `std_srvs/srv/SetBool`.
- Name: `/set_locomotion_enabled` (bikeshed-able, not load-bearing).
- Hosted by: a small side node owned by `WheelfootController`, created in `onInit()`
  and spun on a detached thread — same pattern already used for `cmd_vel_node_`.
  This means the service exists as soon as the controller is configured, independent
  of whether it is currently active.

### Semantics

- `request.data == true` → "I want WALK."
- `request.data == false` → "I want BALANCE."

### Response is synchronous and reflects the real outcome

`response.success` is `true` **only if the mode actually changed as a result of this
call.** Every other case returns `false` with a reason in `response.message`. This is
a deliberate departure from a fire-and-forget service: the caller (joystick node)
needs to know immediately whether it worked.

Rules, in order:

1. **`data == false` (go to BALANCE):**
   - If current `mode_ == WALK`: switch to `BALANCE`, reset `balanceEnteredTime_` to
     now, return `success=true`.
   - If current `mode_ == BALANCE` already: return `success=true` (idempotent — the
     requested state already holds).
   - If current `mode_ == STAND`: return `success=false`,
     `message="Still in STAND, not yet in BALANCE"`.
   - This direction is never blocked by a stability check — going to the safe state
     is always allowed once reachable at all.

2. **`data == true` (go to WALK):**
   - If current `mode_ == WALK` already: return `success=true` (idempotent).
   - If current `mode_ == STAND`: return `success=false`,
     `message="Still in STAND, not yet in BALANCE"`.
   - If current `mode_ == BALANCE`: compute
     `elapsed = now - balanceEnteredTime_`.
     - If `elapsed >= min_balance_duration` (default 5.0s, see Parameters): switch to
       `WALK`, return `success=true`.
     - Else: return `success=false`,
       `message="Balance held for {elapsed:.1f}s, need {min_balance_duration:.1f}s"`.

3. **Re-arming:** every time `WALK -> BALANCE` happens (rule 1, first bullet),
   `balanceEnteredTime_` resets. The 5-second hold has to be earned again before the
   next `WALK` request can succeed — it is not a one-time unlock for the lifetime of
   the controller.

### Thread-safety: service callback vs. realtime control loop

The service callback runs on a different thread than `update()`/`onUpdate()` (the
realtime control loop driven by `controller_manager`). To let the response reflect
the *actual* outcome without blocking the realtime thread:

1. The service callback posts a request: an atomic struct `{ target_mode, seq }`
   (seq is a monotonically increasing counter), then polls (sleep ~1ms) for up to a
   bounded timeout (default 100ms — generous versus one control period) waiting for
   a matching `{ seq, success, reason_code }` result written by `onUpdate()`.
2. `onUpdate()`, once per cycle, checks if there's an unprocessed request (`seq` newer
   than last processed). If so, it evaluates the rules above against the *current*
   `mode_`/`balanceEnteredTime_` (both of which only `onUpdate()` ever writes) and
   writes the result atomically, tagged with the same `seq`.
3. `reason_code` is a small enum (`NONE`, `STILL_IN_STAND`, `NOT_STABLE_YET`), not a
   dynamic string — avoids passing non-trivial objects across threads. The service
   callback maps the code (plus the elapsed/required duration, passed as plain
   doubles in the same atomic result struct) to the `response.message` text shown
   above.
4. If the timeout elapses with no result (e.g., controller not active and `onUpdate()`
   never runs), return `success=false`, `message="Controller not active"`.

No mutex is needed — every field in the request/result structs is a primitive written
by exactly one side and read by the other, so plain atomics suffice.

## Parameters

- `ControllerCfg.balance_mode.min_balance_duration` (double, default `5.0`): seconds
  `BALANCE` must be held before a `WALK` request is allowed to succeed. Follows the
  existing `declareAndCheckParameter` convention used throughout this file.

## What's left to the builder

- The actual `BALANCE` control law (pitch/pitch-rate → wheel command). Tracked as a
  separate, not-yet-settled design conversation.
- Exact service/topic name bikeshedding, if desired.
- Whether `onUpdate()`'s per-cycle request check belongs in a new
  `handleBalanceMode()`/mode-switch helper or inline in the `switch` — implementation
  detail, pick whatever reads cleanest next to the existing `handleWalkMode()`/
  `handleStandMode()` pair.
