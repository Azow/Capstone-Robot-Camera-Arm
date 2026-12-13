# Controller jogging: plan

Driving the arm live from an Xbox controller.
Related decisions are in `control_system_decisions.md` (D-05 buffering, D-06 units on the PC,
D-09 path streaming, D-32 stop layers). Status: **Built in simulation** (2026-11-22): build
steps 3–7 and the keyboard pad. Camera-frame limits added 2026-12-02. The real Xbox
controller works through Windows XInput (`arm_teleop`'s `xinput_pad`, 2026-12-03), checked
against the simulated arm. Not yet tried on the real board (step 8). See "As built" at the
end. How to run it today: `src/arm_teleop/README.md`.

## 1. Goals

- Move the camera by hand from a controller, responsively (about 60–100 ms stick to motion).
- Controls are in the **base frame**: the left stick moves the camera in x/y, not Theta/R. The
  camera keeps facing the same way while it moves (heading lock).
- No firmware change. The bridge streams short `SEG` segments into the board's existing queue.
- One source of truth for joint limits, speeds and accelerations (see section 7).

Not goals for now: camera-frame control ("forward = where the camera looks"), rotating about the
lens instead of the wrist, homing, step-loss detection. See section 10.

## 2. Working assumptions

- **No skipped steps.** The motors are open loop (no encoders), so the board's step count is
  taken as the true position. This holds as long as every move respects the acceleration
  limits. If a motor does skip, all positions (RViz, IK, soft limits) are off by the skipped
  amount until the arm is homed again. That is handled later (section 10), not here.
- **Wrist as the control point.** The left stick moves the Yaw axis (the wrist). The lens is
  about 13 mm from the Yaw axis and 13 mm from the Pitch axis. With heading lock the lens moves
  parallel to the wrist, so this only matters for pan/tilt, which turn about the wrist. The
  pivot is a config offset (default 0) so it can move to the camera centre once that's measured.

## 3. Controls (Xbox)

| Input | Fingers | Action |
|---|---|---|
| Left stick | Left thumb | Wrist x / y in the base frame (heading locked) |
| LT / RT | Middle fingers | Z down / up |
| Right stick X / Y | Right thumb | Yaw (pan) / Pitch (tilt) |
| RB / LB | Index fingers | Focus ring: RB toward close focus, LB toward infinity |
| B | | Stop and lock: ramps to a stop and ignores the controller. Press B again to unlock. Motors stay on. |
| PC (editor Arm row) | | Motors on/off (existing), Jog on/off (new) |

- **Linear response:** velocity = stick deflection × that axis's jog speed cap. No expo, no
  presets for now.
- **LB / RB are buttons**, so focus moves at a fixed rate while held: the whole 300° throw in
  about 6 s (0.87 rad/s).
- **B toggles a lock.** First press: accel-limited stop (via `/arm/stop`) and the controller is
  locked. Second press: unlocks, but only takes effect once every stick and trigger is back at
  rest, so the arm can't jump the moment you press B. The lock lives in `arm_teleop`; while
  locked it publishes zeros.
- **Starts locked.** The controller is locked when `arm_teleop` starts and whenever the PC Jog
  toggle is switched on. If `/joy` stops arriving for 150 ms (cable pulled, pad off),
  `arm_teleop` locks; when the pad comes back you press B to unlock.
- **Speed:** full stick = that joint's jog speed cap. No slider or presets; change the caps in
  the source of truth.
- **USB** connection for now (`xpad` driver numbering).
- Axis/button numbers and signs live in a YAML file, not in code. They differ between USB
  (`xpad` driver) and Bluetooth (`xpadneo`), and the directions are set on the real arm.
- **Trigger quirk:** with `joy`, LT/RT read 0 (half pressed) until first pressed, then rest at
  +1 and go to −1 when fully pressed. `arm_teleop` ignores each trigger until it has seen it at
  rest, otherwise Z would move on its own as soon as jogging starts.

## 4. Architecture

```
joy_node ──/joy──▶ arm_teleop ──/arm/jog──▶ arm_bridge (jog mode) ──SEG──▶ board
(driver)          (mapping, B lock)         (base-frame velocities) (kinematics, limits,
                                                                     accel, streaming)
```

- **`joy_node`** (ROS `joy`, already installed on Jazzy): `autorepeat_rate: 50` so a stick
  held still still publishes at 50 Hz (default is 20 Hz, too slow for the timeout below);
  `deadzone: 0.05`.
- **`arm_teleop`** (new, small): maps `/joy` to base-frame velocity requests, scaled −1..1 per
  axis. Publishes `/arm/jog` on every `/joy` message. B toggles the lock (first press also calls
  `/arm/stop`).
- **`/arm/jog`** (new message): normalised requests `vx, vy, vz, yaw_rate, pitch_rate,
  focus_rate`, each −1..1, plus a timestamp. The bridge turns them into real units with the jog
  speed caps. Anything else (a GUI, later camera-frame IK) can publish it too.
- **`arm_bridge` jog mode**: does all the motion work in its existing 20 ms serial thread,
  which is the only code allowed to talk to the board. It has to be in the bridge because only
  the bridge knows the **commanded** position. `/joint_states` lags about 60 ms behind it.

## 5. The bridge's jog loop

Every 20 ms (the existing `poll_period`):

1. **Read the request.** Take the latest `/arm/jog`. If it's older than 150 ms (controller
   unplugged, battery flat, node crashed), use all zeros. That's a normal accel-limited stop,
   not a fault.
2. **Convert x/y to joints.** With r = 0.0251 m + R (the wrist's distance from the Theta axis,
   measured from the URDF by `ArmModel`):
   ```
   ṙ = (x·ẋ + y·ẏ) / r        → R velocity
   θ̇ = (x·ẏ − y·ẋ) / r²       → Theta velocity
   yaw velocity = yaw_rate − θ̇   (heading lock)
   ```
   Z, Pitch and Focus map straight through. (Signs and Theta's zero direction come from
   `ArmModel`; the formulas here are written for x along Theta = 0 and Yaw turning the same
   way as Theta.)
3. *(Superseded 2026-12-02 by camera-frame limits, see the end of this document.)*
   **Limit acceleration using the joint limits.** At a given position the joint velocities
   are linear in the base-frame velocity. So the bridge moves the commanded velocity toward the
   request by the largest fraction (0..1) that keeps **every** joint within its `max_accel` and
   jog speed cap. Using one fraction for all joints keeps the direction exact. No separate x/y
   acceleration setting: it all comes from the joint limits. Two side effects:
   - Yaw's limits also limit sideways motion, because heading lock moves Yaw whenever Theta turns.
   - Near the centre, θ̇ grows with 1/r², and the same check slows the motion automatically.
4. **Brake for limits.** For each joint, if stopping from its current speed (v²/2a) would cross
   a soft limit, slow down now so it stops on the limit. The reach ring (r from 0.025 to
   0.415 m) is a limit in x/y. When pushing into it at an angle, drop the part of the motion
   going into the ring and keep the part along it, so the wrist slides around the edge instead of
   stopping dead.
5. **Accumulate the target.** The board takes absolute positions, so the bridge keeps its own
   commanded target: wrist x, y, camera heading, Z, Pitch, Focus. It adds velocity × dt each
   tick, then converts exactly: Theta = atan2(y, x), R = √(x² + y²) − 0.0251, Yaw = heading −
   Theta. Accumulating x/y and heading (instead of the joint positions) keeps straight lines
   straight and stops the heading from slowly drifting.
6. **Stream.** Send one `SEG 20000 <6 targets>` per tick, keeping about 60 ms (3 segments)
   queued. `GO` once the first segments are queued. Once every velocity has reached zero, send
   `END` and the board finishes with `DONE` and goes `IDLE`. The next request starts a new jog.

### Lookahead (buffer)

Lookahead = segment length × segments queued. It is both the lag and how big a PC/USB hiccup
the queue can ride out. These are the same number, so it's a trade-off.

- Minimum about 40–50 ms: one 20 ms loop plus WSL/usbipd jitter.
- **Start at 60 ms.** It's a parameter (`jog_lookahead`). The bridge counts underruns and logs
  the lowest queue margin it saw. If WSL causes underruns, raise it toward 100 ms. Above 100 ms
  it starts to feel sluggish.
- An underrun isn't harmless. The firmware then stops every joint in a fixed 100 ms
  (`kRampTicks`), which is much harder than the configured accelerations and may skip steps.

### Why this is fine on the link

USB CDC (12 Mbit/s; the baud setting is ignored). A `SEG` line is about 60 bytes, so 50 Hz is
about 3 KB/s. `link.request()` waits for each reply (about 1–2 ms natively, more with spikes
under WSL). Two requests per tick (`SEG` + `STATUS`) fit easily in 20 ms. USB doesn't drop
single messages, so sending duplicates wouldn't make anything more reliable.

## 6. Safety and modes

| Layer | What it covers | Result |
|---|---|---|
| Jog on/off (PC) | Controller does nothing unless jogging is switched on. **Off at startup.** | Requests ignored |
| B button (lock) | Operator wants it to stop now | Accel-limited stop via `/arm/stop`; controller locked until B is pressed again |
| 150 ms timeout (`arm_teleop`) | Controller lost (`/joy` stops) | Publishes zeros, locks; B to unlock |
| 150 ms timeout (bridge) | `arm_teleop` lost (`/arm/jog` stops) | Accel-limited stop |
| 250 ms watchdog (board) | PC or USB lost | Firmware ramp-down, `! WATCHDOG` |
| Soft limits (bridge + board) | Driving past a limit | Bridge brakes; board refuses past it (`OUT_OF_LIMITS`) |
| Motors off (PC) | Everything else | Existing |

**One owner of motion at a time:** jog, path run (Run on arm), and the manual jogging window
all feed the same queue.
- Jogging starts only when the board is `IDLE`, motors are on, and no path is running.
- Run on arm and the jog window are refused whenever Jog is on, even with the arm still, with
  the message "Turn Jog off first". Nothing switches modes on its own.
- Stop / Esc in the editor ends a jog the same as a path.

## 7. Configuration and sources of truth

- **Joint limits, speeds, accelerations:** one source of truth, being set up separately (see
  that document). The jog reads from it. Nothing here keeps its own copy. Right now position
  limits are in both the URDF (used by the IK) and `arm_bridge/config/arm.yaml` (used by the
  bridge and board). That gets resolved there. (Resolved 2026-11-22: both now come from
  `src/arm_config/config/arm.yaml`, D-39.)
- **Theta range for now: unlimited while jogging** (continuous, like the URDF currently marks
  it), until the real cable range is known. Then it comes from the source of truth. Because
  atan2 jumps at ±π, the bridge unwraps Theta: each tick it picks the angle nearest the previous
  target, so crossing the −x axis just keeps turning. With heading lock, Yaw unwinds by the same
  amount, so Yaw's limit (once set) is what bounds how far you can circle.
- **Yaw range:** set in the source of truth later. Heading lock uses up Yaw range whenever Theta
  turns, so Yaw needs at least Theta's range plus the pan range. If Yaw hits its limit, sideways
  motion in that direction stops.
- *(Superseded 2026-12-02: the per-joint caps are gone; jogging's limits are on the camera,
  `jog:` in `arm.yaml`. See "Camera-frame limits" at the end.)*
- **Jog speed caps** (new, per joint, lower than `max_velocity`): `max_velocity` is currently
  the bench spin-test maximum (e.g. Theta 7.5 rad/s). With the current `max_accel` that takes
  3.75 s to reach and 14 rad to stop from, which is far too much to steer by hand. The caps
  belong with the other limits in the source of truth.

  Proposed starting caps (for the source of truth to adopt or change), with time to reach full
  speed and distance to stop at the current `max_accel`:

  | Joint | Jog cap | Reach / stop | Note |
  |---|---|---|---|
  | Theta | 0.5 rad/s | 0.25 s / 0.06 rad | 0.2 m/s sideways at full reach |
  | Z | 0.1 m/s | 0.33 s / 17 mm | |
  | R | 0.1 m/s | 0.33 s / 17 mm | |
  | Yaw | 1.0 rad/s | 0.25 s / 0.13 rad | Must cover Theta's rate (heading lock) plus panning |
  | Pitch | 0.5 rad/s | 0.13 s / 0.03 rad | |
  | Focus | 0.87 rad/s | 0.09 s / 0.04 rad | Full 300° throw in about 6 s |
- **Geometry** (0.0251 m wrist offset, axis directions, which way each joint moves): from the
  URDF through `camera_path_ik.arm_model`, like the IK. Not hardcoded.
- **Controller mapping** (`arm_teleop` YAML): axis/button numbers, signs, deadzone. Left stick
  up is always the URDF base frame's +x (no rotation setting).
- **Bridge jog parameters:** `jog_lookahead` (0.06 s), `jog_timeout` (0.15 s), pivot offset (0).

## 8. Build steps

Each step is testable before the next.

1. **Controller in WSL.** Pass the pad through with usbipd, then check
   `ros2 run joy joy_node` and `ros2 topic echo /joy`. The stock WSL kernel may lack the
   joystick drivers. If so, the options are a custom WSL kernel or reading the pad on Windows.
   Do this first: it can change the architecture.
2. **Source of truth for limits** (separate document): the jog depends on it for the Theta, Yaw
   and jog speed limits.
3. **`/arm/jog` message** in `camera_path_interfaces`.
4. **`arm_teleop`:** mapping YAML, trigger rest handling, B lock toggle. Test with recorded
   `/joy` (`ros2 bag`) and plain pytest for the mapping.
5. **Bridge jog maths** as plain Python, no ROS (like `planner.py`): polar conversion,
   heading lock, the accel fraction, limit braking, target accumulation. Unit tests: straight
   lines stay straight, the heading doesn't drift, no joint goes over its limits, stops on
   time-out, slides along the reach ring.
6. **Bridge jog mode:** the loop in the serial thread, motion ownership, underrun counting.
   Test against `fake_board` in RViz.
7. **Editor:** Jog on/off toggle and a "Jogging" indicator in the Arm row.
8. **Real board:** low jog caps first; set the mapping signs; tune `jog_lookahead`.

## 9. Testing without hardware

`ros2 launch camera_path_ik preview.launch.py arm:=fake` already runs the bridge against the
fake board, with the arm shown in RViz. Add `joy_node` + `arm_teleop` to drive it from the real
controller before the arm is connected. The fake board plays `SEG`s like the real one, so lag,
heading lock and limits can all be checked on screen.

## 10. Later

- **Homing + a Re-home button:** resets drift if steps are ever skipped (D-20, D-33; `HOME` is
  not implemented yet).
- **Watch the switches during motion:** a gate triggering where the step count disagrees means
  the position is wrong. Stop and ask for a re-home (helped by D-28 half-vane flags).
- **Pivot at the camera centre:** pan/tilt about the lens, with Theta/R compensating.
- **Firmware `JOG <velocities> <ttl_ms>`:** a velocity command the board ramps to and that
  each new message replaces. Lag drops to about one round trip while a hiccup of up to
  `ttl_ms` is still tolerated. Only if the 60 ms queue feels laggy or underruns.
- **Camera-heading control:** "stick up = the way the camera faces", flat (Z stays on the
  triggers). Cheap: the bridge already tracks the heading for heading lock, so it's one
  rotation of the stick vector per tick, no IK. Panning while moving then curves the path
  (like a drone). Could be a second mode on the View button, with base frame kept for the
  bench. Full 3D view-direction control (forward along the tilted line of sight) is not
  planned: it fights the Z triggers.
- **Expo curve / speed presets.**

## 11. Open questions

| # | Question | Default until answered |
|---|---|---|
| J1 | ~~Focus direction and speed?~~ Decided: RB near, LB infinity; full throw in about 6 s. | |
| J2 | ~~After B?~~ Decided: B locks, B again unlocks once all sticks are at rest; comes back locked after a disconnect. | |
| J3 | Jog speed cap values for each joint. (Decided: fixed caps only, no slider.) | Set in the source of truth |
| J4 | ~~USB or Bluetooth?~~ Decided: USB for now. | |
| J5 | ~~Which way is stick up?~~ Decided: always base +x. | |
| J6 | ~~Jog on/off on the controller?~~ Decided: PC toggle (off at startup) plus the B lock. | |
| J7 | ~~Automatic focus?~~ Decided: purely manual (RB/LB). | |

## As built (2026-11-22)

What exists, and where it differs from the plan above:

- **`/arm/jog`** is `camera_path_interfaces/JogCommand`. `ArmStatus` gained `jog_enabled` and
  `jogging`. `/arm/jog_enable` (SetBool) is the PC Jog toggle; the editor's Arm row has a
  Jog on/off button, and Run on arm is refused while Jog is on.
- **Jog maths:** `arm_bridge/jog.py` (tests: `arm_bridge/test/test_jog.py`). Accel limiting
  interpolates the *joint* velocities toward the target with one shared fraction (same
  effect as section 5 step 3: the direction is kept and every joint stays within its
  `max_accel`). A joint the shared fraction didn't slow enough for a limit brakes on its own,
  and no target ever passes a limit.
- **Limits while jogging:** the tighter of `arm.yaml` and the URDF, so the reach ring and Z
  travel hold even while `arm.yaml`'s limits are opened to ±1000 for the bench.
- **Jog speed caps** were `jog_velocity` per joint in `arm.yaml` (replaced 2026-12-02 by
  the camera-frame limits below). Full stick: x/y at R's cap, Z at Z's, pan at Yaw's,
  tilt at Pitch's, focus at Focus's.
- **Queue:** the bridge keeps `jog_lookahead / 20 ms` segments queued (3 at 60 ms) plus the
  one playing, topping up after each `STATUS`. Underruns are counted and reported.
- **B lock:** locking publishes zeros, so the bridge does an accel-limited stop. It does
  *not* call `/arm/stop` (that is the board's fixed 100 ms ramp, harder than the accel
  limits). Esc / Stop still sends `STOP`.
- **Restart rule:** after Jog is switched on, after a Stop, and after an underrun or
  watchdog stop, the bridge waits for an all-zero request before it starts a new jog.
- **`arm_teleop`** (new package): `mapping.py` (logic, tests in `test/test_mapping.py`),
  `teleop_node.py`, and `config/xbox.yaml`. Publishes `/arm/jog` on a 50 Hz timer (not on
  every `/joy`), and `/arm_teleop/locked`. The YAML assumes Jazzy `joy_node`'s SDL layout
  (axes LX LY RX RY LT RT; LB = 9, RB = 10). **Check it in step 1.**
- **Keyboard pad** (`ros2 run arm_teleop keyboard_pad`): a window that publishes `/joy`
  laid out from the same YAML, so the whole chain runs as it would with the controller.
  W/S/A/D left stick, R/F triggers (Z up/down), arrows right stick, Q/E LB/RB, Space = B,
  Shift = half deflection.
- **Launch:** `ros2 launch camera_path_ik preview.launch.py arm:=fake jog:=keyboard`
  (or `jog:=joy` for the controller through `joy_node`). Replaced 2026-12-03
  (`docs/ui_tidy_plan.md`): there is no `jog:` argument now; the input is chosen in the
  editor's Controller tab.
- **At home** (R = 0) the wrist is on the inner edge of the reach ring, on Theta = 0's side
  (base −x). Pushing straight at the Theta axis (+x from home) does nothing; move outward
  or sideways first.

## Camera-frame limits (2026-12-02)

**Why.** With per-joint caps, a line across the reach slowed down toward the middle: x/y
speed v at radius r needs Theta (and Yaw, for heading lock) at v/r, and Theta's 0.5 rad/s cap
bound anywhere inside 20 cm at 0.1 m/s. Now the speed and acceleration limits are on the
camera, so the wrist moves at the same speed anywhere in the reach.

**Decisions** (asked and answered):
- Separate limits for lateral (x/y), Z, pan and tilt (and focus). Lateral is **one limit on
  the velocity vector**: speeding up, slowing down and turning all count against it.
- Left stick stays **base-fixed** (stick up = base +x). The point that moves at the set
  speed is the **wrist (Yaw axis)**, as before; panning turns about the Yaw axis.
- Near the Theta axis, where Theta/Yaw physically can't keep up: **slow down along the
  line and stay straight**, only where the hardware forces it.
- `jog_velocity` removed. Joints are held back only by their real `max_velocity` /
  `max_accel`. `arm_config` refuses a leftover `jog_velocity` with a message.

**Config** (`arm.yaml`, top level; `ArmConfig.jog`, `None` if absent: jogging unavailable):
```yaml
jog:
  lateral: {speed: 0.1, accel: 0.3}    # m/s, m/s^2
  z:       {speed: 0.1, accel: 0.3}
  pan:     {speed: 1.0, accel: 4.0}    # rad/s, rad/s^2
  tilt:    {speed: 0.5, accel: 4.0}
  focus:   {speed: 0.87, accel: 10.0}
```

**How (`arm_bridge/jog.py`, each 20 ms step):**
1. *Camera ramp.* x/y moves toward the stick by at most `lateral.accel * dt` as a vector;
   Z, pan, tilt, focus by their own accels. Z/tilt/focus are also kept within their one
   joint's `max_velocity` / `max_accel` (they drive a single joint each).
2. *Lateral limit.* First the change in x/y velocity is shortened by one fraction until
   Theta and R can follow it within max_accel (so a turn just takes a little longer). Then
   the speed is cut, keeping the direction, to the smaller of:
   - this step: Theta and R may change by at most `max_accel * dt` from last step's planned
     velocities;
   - the **lookahead**: along the line the wrist is heading, a backward pass of time-optimal
     path parameterization (in w = speed², constraints |q' ṡ + q'' w| ≤ max_accel and
     |q'| s ≤ max_velocity for the wrist angle (Theta and Yaw, tighter of the two) and
     radius (R), and |ṡ| ≤ lateral accel). The horizon is twice the lateral stopping
     distance plus 5 mm, ending in a stop, or ends where the line leaves the reach ring (the
     ring brake takes over there). Away from the axis it returns the full speed.
   Lateral planning uses 95% of max_accel (`PLAN_ACCEL`): velocities are planned at each
   step's start, but the board moves straight between targets, and near the axis that
   segment velocity changes up to ~4% faster.
3. *Joints.* As before (polar, heading lock). Pan gets what is left of Yaw's speed and
   accel after the heading lock.
4. *Limit braking.* Unchanged (reach ring slide, position limits).
5. *Guard.* The old shared-fraction accel limit and a velocity scale, against the hardware
   limits; normally idle.
6. *Accumulate* in x/y/heading as before. The next ramp starts from the camera velocity
   actually moved; joint accel limits ramp from last step's **planned** joint velocities
   (`qd_plan`): near the axis the segment velocity runs about half a step's acceleration
   ahead of the planned one, and ramping from it would add that every step.

**Result** (sim, `arm.yaml` values; a line driven +x across the reach at offset d from the
Theta axis): constant 0.1 m/s for d ≥ 0.1 m; slows only near the middle for closer passes
(minimum 0.086 m/s at d = 6 cm, 0.054 at 3 cm, 0.048 at 2.6 cm, just outside the 2.51 cm
inner ring); the line stays straight to < 0.001 mm; Theta/R/Yaw stay within max_accel.
About 0.3 ms of CPU per step.

**Known trade-offs:**
- R's `max_accel` (0.3) equals the lateral accel, so with the 5% margin, starting or
  stopping a purely radial move ramps ~5% gentler than `lateral.accel`. Raise R's
  `max_accel` slightly (if the hardware allows) to get the full lateral accel radially.
- Turning the stick sharply toward a line that passes close to the axis can need a harder
  slow-down than `lateral.accel` (the hardware forces it); away from the axis it can't.
- At the reach ring the radial part is still dropped by the ring brake (sliding along the
  edge), which is a sharper change than `lateral.accel`, as before.
- Tests: `arm_bridge/test/test_jog.py` (constant speed across the reach, slowing only near
  the axis and staying straight, one vector accel limit, pan giving way to the heading lock,
  hardware limits) and `arm_config/test/test_arm_config.py` (the `jog:` section).

