# arm_bench

Bench test tools for the arm's motors: **motor_test**, a window with these tabs:

- **Speed / accel test**: each joint's top speed and acceleration before it skips steps.
  Its **Calibrate** box (range and steps per unit, see [Calibrate](#calibrate)) is built
  but **hidden for now** (`SHOW_CALIBRATE = False` in `motor_test.py`): set it to `True` to
  bring it back. Home & offset finds the origins.
- **Homing**: tunes the StallGuard homing of Z, R and FOCUS, and suggests `homing:` values
  for arm.yaml. Home (trace) works on either build; the scans and Auto sgt need the bench
  build.
- **Home & offset**: home one joint, jog it to the origin (the RViz start pose), and get
  its homing offset (`gate_at` / `stop_at`) to paste into arm.yaml (see
  [Home & offset](#home--offset)). Either build.

Below them, a second row of tabs: **Results** (the saved speed tests) and **Console / log**
(type board commands by hand).

There are no encoders, so skipped steps are found with a **visual marker**: every test runs
out-and-back cycles and ends where it started. If the marker still lines up, no steps were
lost. A skip loses 4 full steps at once (7.2° at the motor shaft), so it shows, and it adds
up over the cycles.

## Run it

```
colcon build --packages-select arm_config arm_bridge arm_bench && source install/setup.bash
ros2 run arm_bench motor_test --port /dev/ttyACM0
```

No other ROS nodes are needed: it talks to the board over serial directly, using
arm_bridge's code. To try it without hardware, start the fake board first:

```
ros2 run arm_bridge fake_board            # then pick /tmp/fake_octopus as the port
```

Options:

- `--port`: the board's serial port. Default: the first port found (`/dev/octopus`,
  `/dev/ttyACM*` or `/tmp/fake_octopus`, sorted), else `/dev/ttyACM0`. The port box lists
  what it finds and takes a typed port.
- `--config`: the arm.yaml to use. Default: the installed copy of arm_config's
  `config/arm.yaml`, else the source tree's. It is checked by arm_config's loader, the same
  check arm_bridge makes. See `src/arm_config/README.md`.
- `--data-dir`: where results, ranges and stall results are kept. Default `~/arm_bench`.

## Firmware build

The window works on either build of `firmware/arm_firmware_v3/arm_firmware_v3.ino`. The
**bench build** (`#define BENCH_TESTS 1`) adds these commands, and the window uses them only
when they are there:

- `ENABLE <joint>` / `DISABLE <joint>`: power single joints. `STATUS` shows `power=`.
- `STALLSEEK FOCUS ...`: the old focus stall test (that tab was removed 2026-12-12; the
  command is still in the firmware, unused by the window).
- `SGSCAN ...`: the Homing tab's scans and Auto sgt.

What needs the bench build:

- **Speed / accel test**: works on the run build. The Power row, its "only" button and
  "Only the selected joint" need the bench build; on the run build use Enable all and
  Disable all.
- **Homing**: Home (trace) works on either build. The scans, Auto sgt and the Power row's
  "Power only this" need the bench build.
- **Console / log**: works on either build. `HELP` lists the bench commands only on the
  bench build.

Connecting sends the board its driver table from arm.yaml, then `LIMITS` and the homing
settings, the same as arm_bridge does. So connecting is enough and nothing has to be pasted
in. If the board already has a different table (arm.yaml changed since the board was set up),
the connect fails and says to reset the board. To set the board up by hand, paste the output
of `ros2 run arm_config arm_config_board_lines` into a serial terminal.

The board's limits come from its HELLO reply, not from constants in the window:

- `max_rate`: the board's top speed per joint. The speed boxes stop at 38,000 steps/s
  (`MAX_TEST_RATE` in `bench.py`), under the board's cap.
- `max_spin_rate`: the fastest an SGSCAN or homing move may go.

The fallbacks (`bench.py`) are used only before the board has answered.

## Using it

1. **Connect**. **Enable all** runs DRIVERS (configures every driver and lists the ones that
   didn't answer), then ENABLE. **Disable all** switches every joint off. Z drops when
   unpowered, so park it at the bottom first.
2. **Power only the joint you test** (bench build). The **Power** row has an on/off
   button per joint (green = on) and a **Power <joint> only** button. The joint is the one
   the current tab is about: the joint picked in the speed test, FOCUS on the stall tab,
   the joint picked on the Homing tab. With **Only the selected joint** ticked (the
   default), picking a joint in the list powers it and switches the others off, once
   anything is on. It always asks before switching Z off ("Keep Z on" keeps Z holding while
   you test another joint). A joint that was switched off has lost its position: it shows
   "unknown" until you **Set lower here** for it. On the run build the Power row is greyed
   out and only Enable all / Disable all work.
3. **Pick a joint** and get it to the **lower end** of the range you want to test: jog it
   there, or switch that joint off, move it by hand, and switch it on again. Line your
   marker up, then **Set lower here** (this position becomes step 0).
4. **Jog** to the other end and **Set upper here**. The upper end can be either side of
   the lower one. Ranges are saved, so next time you only redo step 3 at the same marker.
5. Set **top speed**, **acceleration** (the same rate speeding up and slowing down: a
   symmetric trapezoid), **cycles** and the **pause** at each end, then **Run test**. The
   steps/s and motor rev/s readouts show what the motor actually sees.
6. Check the marker and click **Acceptable** or **Skipped** (add a note if you like). If it
   skipped, realign to the marker and Set lower here again before the next test.

**Esc** or the orange button stops at any time. A test you stopped can still be marked; its
note says it stopped early.

**Space** (or the red button) is the **emergency stop**: it stops whatever is moving and then
disables every driver. It works anywhere in the window and never "clicks" the focused
button. The one exception is typing a command in the Console box while nothing moves.
Disabled motors go limp (Z drops), and the board forgets where they are. This is a software
stop: it needs USB and the firmware to be working, so keep a hand near the power switch.

## Homing tab

Z, R and FOCUS only (stall homing). THETA, YAW and PITCH home to optical gates (D-40):
home them from the Home & offset tab.

Tunes the stall homing of Z, R and FOCUS: the `homing:` block of each joint in arm.yaml,
run on the board. How the homing sequence works, and what the settings mean, is in
`firmware/README.md` under "Stall homing". The joint list is every joint with a `homing:`
block. A note appears if the board can't home one (HELLO `homing=stall`).

- **Joint**, **Power only this**, **Position**: as on the other tabs. The joint must be
  powered and the motors enabled before it can be homed.
- **Home (trace)**: runs the board's HOME for the joint with TRACE, so every StallGuard
  reading comes back. The plot draws each pass against where it stopped (0). A good tune
  drops right before 0, well under the dashed threshold, and the touches land on top of
  each other. The line above the plot says Homed or Failed, and how many stops were caught
  by the backstop instead of the drop. Works on either build.
- **Scan distance**, **Scan toward the stop**, **Scan away from it** (bench build): a plain
  move of that distance at the homing speed, without homing, to see the free-running
  reading. It stops at a stall.
- **Auto sgt** (bench build, TMC5160 joints: Z and R): a binary search over sgt for a
  free-running reading of 300 to 500. Each try scans away and back, and the joint ends
  where it started. On success the sgt box is filled in.
- **homing: values**: the boxes start at arm.yaml's values, and a box that differs from
  arm.yaml turns yellow. Home (trace) sends the boxes to the board as HOMECFG and HOMESG,
  and the scans send them with SGSCAN. arm.yaml is not changed. Home's values stay on the
  board until **Reset to arm.yaml** or a reconnect. The "Blind distance" line shows how far
  the joint moves before the detector is on.
- **Suggested for arm.yaml** is filled in after a finished run, with the reasons. **Copy**
  copies it. **Put the suggestions in the boxes** tries them on the next run. Copy the
  values into arm.yaml by hand, then check them with `ros2 run arm_config arm_config_show`.
- **Overlay earlier runs** keeps the last six runs of the same kind on the plot.
  **Zoom to the stop** shows the last 15 % of the retouch before the stop.

## Calibrate

**Hidden for now** (`SHOW_CALIBRATE` in `motor_test.py`): we home and set offsets with Home &
offset first, and measure lengths later.

The Calibrate box (Speed / accel tab, right) works on the joint picked in "Joint and range":
**origin first, then range**. The origin is the pose the arm starts in in RViz (every joint
at 0). It never writes arm.yaml: it shows the measured keys as YAML, indented as in
arm.yaml's `joints:` section, with a **Copy** button, and checks them with arm_config (green:
arm.yaml with these values loads). Paste them over the same keys yourself. The drives into
hard stops are `SGSCAN` (bench build), at the joint's homing speed, current and `sgt`.

| Joint | Steps | Gives |
|---|---|---|
| THETA, YAW | Home to the gate; Measure 2 full turns (each: clockwise nearly a turn, HOME finds the gate again, then a turn back counterclockwise so the cables never wind past one turn); jog to the origin, Set origin here | `steps_per_unit` (steps per turn / 2π, with the spread), `homing.gate_at` |
| PITCH | Home to the gate (the lowest point); jog to level, Mark level (0) = origin; jog to straight down, Mark second angle (−90°, editable) | `homing.gate_at`, `steps_per_unit` |
| Z | Drive down into the base; jog up to the origin (belt just tight, arm just lifting), Set origin here; Find the top (homes up, then drives back to the origin to check; jog and Set origin here again if it is off); optional tape-measured travel origin → top | `homing.stop_at`, `max` (5 mm under the top), `min`, `steps_per_unit` (if measured) |
| R | Home (the stall is the origin); Find the far stop (then back); optional tape-measured travel stop → stop | `homing.stop_at: 0`, `min`/`max` 5 mm inside each stop, `steps_per_unit` (if measured) |
| FOCUS | Home (the infinity stop is the origin); Find the far stop (then back) | `steps_per_unit` (steps between the stops / lens `throw_deg`); its limits come from the lens |

Open choices, marked "DEFAULT, confirm with user" in the window and in `calibrate.py`:

- **Z's min = the origin.** The bottom stall comes past the point where the carriage meets
  the base (belt slack), so it isn't used for a limit. The other choice, origin + 5 mm,
  leaves home (0) outside the limits.
- **R's min = 5 mm above the stall**, as asked, which leaves R's home (0) under its min:
  arm_config accepts it (homing ends at `stop_at − direction × backoff` = 5 mm), but the
  window warns that nothing can move R back to 0.
- Z's measured travel is **origin → top** (not bottom → top: the bottom stall includes the
  slack).

Each HOME re-references the count and every mark moves with it, so marks taken before a
HOME stay at the same physical places. Marks are kept until the window closes (Forget
marks clears them). The fake board (`ros2 run arm_bridge fake_board`) has a far hard stop
for Z, R and FOCUS and a gate tab every turn for THETA and YAW, so the whole flow can be
tried without hardware.

## Home & offset

The quick way to set where each joint's origin is, for any joint with a `homing:` block,
on either firmware build (HOME, moves and SETPOS only):

1. Pick the joint and power it. **Home**: it homes by its arm.yaml `homing:` (gate or
   stall) and stops just off its stop or gate, the same place every time. The other joints
   are then counted as known where they are (SETPOS), so this one can be jogged.
2. Jog (− / + by the step chosen) until the joint is in its RViz start pose. Z homes **up**
   into its top stop, so jog it **down** to the origin. R and FOCUS: the stall is the
   origin (`stop_at: 0`); set an offset only if the start pose is somewhere else.
3. The page shows what the board reads and, live, the offset that position gives:
   **new = arm.yaml's current `gate_at`/`stop_at` − the reading** (after HOME the board
   counts the stop/gate as the current value; at the true origin it reads p, so every
   reading is p too high). THETA and YAW wrap to ±180°.
4. **Use this as the origin** freezes it and shows the YAML (`homing:` → `gate_at:` or
   `stop_at:`), checked with arm_config. **Copy** and paste it over that key in arm.yaml.
   If arm_config objects (a stall joint's limits must stay inside its stop), change
   `min`/`max` with it.
5. `colcon build --packages-select arm_config`, restart arm_bench (and the main app) so the
   board gets the value, then **Home** and **Go to origin (0)** to check the start pose.

The reading is only good while the count is the one this page's HOME set: a HOME or scan
from another tab drops it (Home again); Set lower here / the Calibrate
box's Set origin here also re-reference the count and aren't noticed, so Home again after
using them. A HOME here keeps the Calibrate box's marks for that joint in place. Esc stops.

## Console / log tab

Type a board command as in a serial terminal: `SPIN THETA 3200 800`, `ENDSTOPS`, `INFO`,
`HELP`. The window's messages and the board's replies are shown above the box. `HELP` lists
the commands this build has. The box is off while something moves. SPIN blocks the window
until it finishes and makes the board forget its position.

## Results tab

The speed tests you marked, from `results.csv`, newest first. **Only this joint** (on by
default) shows the joint picked in the speed test.

## What it saves

In `--data-dir` (`~/arm_bench`):

- `results.csv`: one row per marked test: time, joint, result, speed and acceleration in
  joint units (deg or mm) and in motor steps/s, steps/s², motor rev/s, travel, cycles,
  pause, the `steps_per_unit` used, and your note. The Results tab shows it, newest first.
  The steps columns stay true even if a gear ratio in `arm.yaml` turns out to be wrong.
- `ranges.yaml`: each joint's upper end, in steps from its lower end. Written when you set
  an end.

The Homing tab saves nothing. Its suggestions are on screen (or on the clipboard after
Copy) for you to put into arm.yaml by hand.

## Limits while testing

The tool opens the board's soft limits wide, so only the range you set keeps a test in
bounds. The top speed box stops at 38,000 steps/s (`MAX_TEST_RATE` in `bench.py`), under the
board's `max_rate` from HELLO. **Jogging is not limited** either, so watch the hard stops
(especially FOCUS, whose lens has hard stops at both ends of its 300° throw).

arm.yaml sets the steps per unit, the default speeds (a quarter of each joint's
`max_velocity` and `max_accel`), the focus stall's current limit, and the driver table and
homing values sent on connect.
