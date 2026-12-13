# Plan: one source of truth for arm hardware config

Status: **Done.** Phases 1–5 built 2026-11-22; the Phase 4 firmware proven on the arm and
the v2 sketch removed 2026-12-11; Phase 6 (docs) done 2026-12-11. Written 2026-11-20 as a
handoff for whoever (human or agent) carries it out. Each phase below is meant to be one PR, done in order.

## 1. Goal

Today the same hardware facts are written down in several places, and some copies have
already drifted. After this work:

- Every hardware number (motors, drivers, slots, microsteps, currents, transmissions, limits,
  speeds, the lens) lives in **one place**: the new `arm_config` package.
- The URDF's joint limits come from that config (the URDF becomes a xacro that reads it).
- The firmware holds **no motor config**, only pins and board wiring. `arm_bridge` sends the
  driver table at connect time, the same way it already sends `LIMITS` (D-06). The board keeps
  every driver disabled until it has that table.
- Python tools (`arm_bench`, `fake_board`, `stall.py`) read `arm_config` instead of keeping
  their own copies of constants.
- Topic and service names are defined once.

## 2. Decisions already made (do not re-open)

| # | Decision |
|---|---|
| 1 | New ament_python package **`arm_config`** owns `arm.yaml` and `lens.yaml`, plus a Python loader. |
| 2 | `camera_arm_v2.urdf` becomes **`camera_arm_v2.urdf.xacro`**. Geometry (origins, axes, meshes, inertia) stays in it. Joint type, limits and velocity come from `arm_config/config/arm.yaml`. |
| 3 | The firmware gets its config **at connect** (protocol v3). Drivers stay disabled, and motion and bring-up commands are refused, until the driver table and limits have arrived. |
| 4 | **Driver slots move into the config too**, along with type, current, microsteps and `invert_dir`. Pin maps (`kSlotPins`, `kEndstopPins`), sense resistors and timing constants stay in the firmware. |
| 5 | Keep `src/arm_description` (v1) as it is. Do not delete it. |
| 6 | The SolidWorks export folder (`src/arm_description_v2/Robotic Camera Arm Prototype Assem 1.SLDASM/`) already has a `COLCON_IGNORE` file. Leave it as it is. |
| 7 | Starting values: **use the URDF's limits**. All values will be updated later; this work moves numbers, it does not re-tune them. |
| 8 | **Theta, Yaw and Pitch stay continuous for now.** In the config this is a per-joint `continuous: true` flag, so turning limits back on is a one-line change. |
| 9 | FOCUS run current is **1000 mA** (the firmware's value). Every copy that says 450 is wrong. |
| 10 | The baseline is current `main` (corrected 2026-11-22; it was `bc13b54`). THETA is **8** microsteps on a 20:360 ring (18:1), steps_per_unit 4583.66, max_velocity 7.9, matching the firmware's `kDrivers`. |
| 11 | Topic and service names go in one Python module. |

## 3. Inventory: what is duplicated today

Use this as a checklist. Every row should end with a single owner.

| Fact | Where it lives today | Owner after |
|---|---|---|
| Joint limits | URDF `<limit>` (used by IK); `arm_bridge/config/arm.yaml` min/max (bridge and board, currently ±1000) | `arm_config/config/arm.yaml` |
| Joint names and board order | firmware `enum Joint` and `kJointNames`; `arm_bridge/protocol.py` `JOINTS`; `arm.yaml` order and `urdf_name`; `ik_node.py` `FOCUS_JOINT` | Protocol contract (`protocol.py` and firmware, checked at HELLO) for board names. `arm_config` for `urdf_name`. |
| Microsteps | firmware `kDrivers`; hand-computed into `arm.yaml` steps_per_unit; `arm_bench/bench.py` (`STEPS_PER_MOTOR_REV`, or `MICROSTEPS` in unpushed work); `arm_bench/stall.py` `MOTOR_STEPS_PER_REV`; docs D-14 and D-37 | `arm_config` |
| Run current | firmware `kDrivers`; `fake_board.py` `FOCUS_RUN_CURRENT` (450, wrong); `stall.py` `RUN_CURRENT` (450, wrong); firmware comment (450, wrong); docs D-14 table | `arm_config` |
| Driver slot, type, `invert_dir` | firmware `kDrivers` | `arm_config` |
| steps_per_unit | typed by hand in `arm.yaml`, with the inputs only in comments | **computed** by `arm_config` from microsteps and transmission |
| Transmission (teeth, belts) | `arm.yaml` comments; `stall.py` `MOTOR_GEAR_TEETH`; docs D-14 table | `arm_config` |
| Focus throw | `lens.yaml` `throw_deg`; `arm.yaml` FOCUS `max: 5.236` | `arm_config/config/lens.yaml` (FOCUS min and max are derived from it) |
| Board caps (`kMaxRate`, `kMaxSpinRate`, watchdog, segment limits, minimum stall current) | firmware; `bench.py` `BOARD_MAX_RATE`; `stall.py` `MAX_RATE`, `MIN_CURRENT`; `fake_board` defaults; `protocol.py` `MIN/MAX_SEGMENT_US` | Firmware. Reported in `HELLO`; Python reads them from there. `protocol.py` keeps the segment limits as part of the versioned contract, and the bridge checks them against HELLO. |
| Topic and service names | string literals in `ik_node.py`, `path_panel.py`, `path_node.py`, `jog_panel.py`, `bridge_node.py` | `camera_path_interfaces/topics.py` |
| Motor model descriptions | comments in the firmware, `arm.yaml` and the docs D-14 table | `arm_config/config/arm.yaml` comments; everything else points there |

Things that are **not** duplication and stay where they are: firmware pin maps, `kRSense*`,
tick rate, queue size, protocol error and event names (the versioned protocol contract), and
IK tolerances.

## 4. The new config schema

`src/arm_config/config/arm.yaml`. `joints` is a **mapping keyed by board name**, in board
order. PyYAML keeps the order, and the loader checks it equals `protocol.JOINTS`. A mapping,
not a list, so xacro can index it: `cfg['joints']['Z']['min']`.

Starting values below are the baseline (decisions 7–10). Keep the motor and transmission
comments from the current `arm.yaml` next to each entry; that becomes the only place they
are written.

```yaml
full_steps_per_rev: 200          # every motor is 1.8 deg
lens: lens.yaml                  # same directory

joints:
  THETA:
    urdf_name: Theta
    kind: revolute               # revolute (rad) | prismatic (m) | focus (rad of the lens ring)
    continuous: true             # TEMPORARY for testing. min/max kept for when it is turned off.
    min: -3.14
    max: 3.14
    home: 0.0
    max_velocity: 7.9
    max_accel: 2.0
    microsteps: 8                # per joint: every driver on the joint uses it (D-12)
    transmission: {motor_teeth: 20, joint_teeth: 360}   # 18:1, measured 2026-11-14
    drivers:
      - {name: THETA, slot: 7, type: TMC5160, run_current_ma: 2000, invert_dir: false}
  Z:
    urdf_name: Z
    kind: prismatic
    continuous: false
    min: -0.3
    max: 0.45
    home: -0.3                   # rests at the bottom (D-27)
    max_velocity: 0.45
    max_accel: 0.3
    microsteps: 16
    transmission: {belt_pitch_mm: 2.0, pulley_teeth: 20}   # GUESS (GT2, 20 T)
    drivers:                     # Z1 must be listed first: Z's endstop is on Z1's slot
      - {name: Z1, slot: 6, type: TMC5160, run_current_ma: 2000, invert_dir: false}
      - {name: Z2, slot: 5, type: TMC5160, run_current_ma: 2000, invert_dir: false}
  R:
    urdf_name: R
    kind: prismatic
    continuous: false
    min: 0.0
    max: 0.39
    home: 0.0
    max_velocity: 0.45
    max_accel: 0.3
    microsteps: 16
    transmission: {belt_pitch_mm: 2.0, pulley_teeth: 20}   # GUESS
    drivers:
      - {name: R, slot: 4, type: TMC5160, run_current_ma: 1500, invert_dir: false}
  YAW:
    urdf_name: Yaw
    kind: revolute
    continuous: true             # TEMPORARY
    min: -3.14
    max: 3.14
    home: 0.0
    max_velocity: 5.0
    max_accel: 4.0
    microsteps: 16
    transmission: {motor_teeth: 20, joint_teeth: 277}
    drivers:
      - {name: YAW, slot: 3, type: TMC2209, run_current_ma: 1100, invert_dir: false}
  PITCH:
    urdf_name: Pitch
    kind: revolute
    continuous: true             # TEMPORARY
    min: -1.57
    max: 1.57
    home: 0.0
    max_velocity: 9.0
    max_accel: 4.0
    microsteps: 16
    transmission: {motor_teeth: 16, joint_teeth: 120}
    drivers:
      - {name: PITCH, slot: 1, type: TMC2209, run_current_ma: 1100, invert_dir: false}
  FOCUS:
    urdf_name: Focus             # not in the URDF; ik_node publishes it as an extra joint
    kind: focus
    continuous: false
    limits_from_lens: true       # min = 0, max = radians(lens throw_deg). No min/max here.
    home: 0.0
    max_velocity: 3.0
    max_accel: 10.0
    microsteps: 16
    transmission: {motor_teeth: 60, joint_teeth: 108}      # lens gear ESTIMATED
    drivers:
      - {name: FOCUS, slot: 2, type: TMC2209, run_current_ma: 1000, invert_dir: false}
```

Notes:
- Velocities and accelerations come from the current `arm.yaml`. The URDF's `velocity="1"`
  values are placeholders; the xacro will use `max_velocity` instead.
- **Behavior change:** Z and R get real board limits (Z −0.3..0.45 m, R 0..0.39 m) instead of
  ±1000. That is intended by decision 7. `arm_bench` still opens limits wide for bench tests
  through its own override (`bench_config()` with `WIDE_STEPS`).
- `continuous: true` means: URDF joint type `continuous`, IK unlimited, and the bridge sends
  board limits of ±`WIDE_STEPS` (move that constant from `bench.py` into `arm_config`).

**steps_per_unit is computed**, never typed:

| transmission form | steps per unit |
|---|---|
| `{reduction: k}` | `full * microsteps * k / (2π)` per rad |
| `{motor_teeth: a, joint_teeth: b}` | `full * microsteps * (b / a) / (2π)` per rad |
| `{belt_pitch_mm: p, pulley_teeth: n}` | `full * microsteps / (p * n / 1000)` per m |

An optional `steps_per_unit:` key on a joint overrides the computed value, for a value
measured on the real arm (for example by the focus stall test). The loader logs both values
when the override is used. With the baseline values above, the computed numbers must match
the current hand-typed ones: THETA 4583.66, Z and R 80000, YAW 7053.75 (typed as 7053.71,
which was slightly off), PITCH 3819.72, FOCUS 916.73 (to ±0.01). This is a unit test.

**Validation in the loader** (fail loudly, with the joint name in the message):
- joint keys equal `protocol.JOINTS`, in order;
- slots are 0..7 and unique across all drivers; each joint has at least one driver;
- `type` is `TMC5160` or `TMC2209`; `microsteps` is a power of two from 1 to 256;
- every driver on one joint has the same current (D-12);
- 50 ≤ `run_current_ma` ≤ a per-type maximum. Pick the maximum from the sense resistors in the
  firmware: about 2400 mA RMS for the 5160 with 0.075 Ω (see the firmware comment). For the
  2209, check TMCStepper and the BTT docs;
- `min ≤ max`; `max_rate()` ≤ the board's `max_rate`. This last check happens at connect,
  since the board reports `max_rate`.

`lens.yaml` moves unchanged from `camera_path_ik/config/` to `arm_config/config/`.

## 5. Phases

### Phase 0: setup

- Work on `main` directly (no branches). xacro is already installed (`/opt/ros/jazzy/bin/xacro`).
- Build and run the existing tests, and note the result as the baseline:
  `colcon build && colcon test && colcon test-result --verbose`.

### Phase 1: create `arm_config` — DONE 2026-11-22

As built, differences from the text below:
- `jog_velocity` was in the yaml too (added by the controller-jog work). Replaced on
  2026-12-02 by the top-level `jog:` section (camera-frame limits; see
  controller_jog_plan.md, "Camera-frame limits").
- `load(path=None, board_joints=None)`: arm_config doesn't import arm_bridge (that would be
  circular), so the order check runs only when the caller passes `protocol.JOINTS`.
- `JointConfig.min/max` are the *effective* limits: a continuous joint gets
  home ± `WIDE_STEPS`/steps_per_unit, so the planner, jogging and the bridge need no change.
  The yaml's own min/max are in `limit_min/limit_max` (for the URDF in Phase 3).
- `ArmConfig.reorder` raises `KeyError` (the planner's `PlanError` stays in arm_bridge).
- Current caps: TMC5160 2400 mA, TMC2209 1750 mA (TMCStepper full scale with the firmware's
  sense resistors). Driver names are 1–7 letters/digits (the firmware's `char[8]`).
- `lens.yaml` is copied into arm_config; the camera_path_ik copy is deleted in Phase 2.


- New ament_python package `src/arm_config/`, set up like the others (`package.xml`,
  `setup.py`, `setup.cfg`, `resource/arm_config`). It depends on `python3-yaml` and
  `ament_index_python`.
- Install `config/arm.yaml` and `config/lens.yaml` to `share/arm_config/config/`.
- Python API, roughly:
  ```python
  from arm_config import load, config_dir
  cfg = load()            # installed share dir; falls back to the source tree (like motor_test.py)
  cfg = load(path)        # explicit file
  j = cfg.joint('THETA')  # also cfg.joints (ordered), cfg.lens
  j.steps_per_unit, j.min, j.max, j.continuous, j.drivers, j.unit
  j.to_steps(x), j.to_units(s), j.step_limits(), j.max_rate()
  ```
  Move `JointConfig` and `ArmConfig` (with `to_steps`, `step_limits`, `max_rate`) from
  `arm_bridge/planner.py` into `arm_config`. Move the lens model (`camera_path_ik/lens.py`)
  only if it makes imports cleaner. Otherwise `camera_path_ik` keeps `lens.py` and just loads
  the yaml from `arm_config`.
- Console scripts:
  - `arm_config_show`: prints each joint's computed steps_per_unit, limits in units and in
    steps, and max_rate, so a change can be checked by eye;
  - `arm_config_board_lines`: prints the exact `DRIVER …`, `COMMIT …` and `LIMITS …` lines
    (Phase 4), for pasting into a serial terminal when driving the board by hand.
- Tests: computed steps_per_unit equal the old values; FOCUS max == radians(300); every
  validation error triggers; the order check.
- Do not change any consumer yet.

### Phase 2: Python consumers use `arm_config` — DONE 2026-11-22

As built:
- `arm_bridge.planner` re-exports `ArmConfig`/`JointConfig` and adds `load_config(path=None)`
  (arm_config + the `protocol.JOINTS` order check) and `reorder(config, names, positions)`
  (turns arm_config's `KeyError` into `PlanError`). Callers use `load_config`.
- `JointConfig.motor_steps_per_rev` (full steps × microsteps) replaces bench.py's
  `FULL_STEPS_PER_REV` and stall.py's `MOTOR_STEPS_PER_REV`; `stall.run_current(joint)` and
  `stall.motor_gear_teeth(joint)` replace the constants.
- bridge_node's `config` parameter defaults to `''` (= arm_config's file) and logs the path.
- Z and R now get their real limits; the baseline's failing `test_bridge_jogs_one_joint`
  passes. The fake board's StallGuard model now scales by 1000 mA, not 450.
- Small README fixes in camera_path_ik, arm_bridge and arm_bench (the moved files); the rest of
  the docs stay for Phase 6.


- `arm_bridge`:
  - `bridge_node.py` defaults to `arm_config`'s `arm.yaml` (keep the `config` parameter as an
    override);
  - `planner.py` imports `JointConfig` and `ArmConfig` from `arm_config`;
  - delete `src/arm_bridge/config/arm.yaml` and its `data_files` entry;
  - add `<exec_depend>arm_config</exec_depend>`.
- `arm_bench`:
  - `motor_test.py` loads through `arm_config.load()`;
  - `bench.py` replaces `STEPS_PER_MOTOR_REV` with `full_steps_per_rev * joint.microsteps`
    and uses `WIDE_STEPS` from `arm_config`;
  - `stall.py`: `MOTOR_GEAR_TEETH` and `MOTOR_STEPS_PER_REV` come from FOCUS's transmission
    and microsteps, and `RUN_CURRENT` from FOCUS's driver current (1000).
    `MAX_RATE` and `MIN_CURRENT` move to Phase 4 (read from HELLO); until then leave them,
    with a `# TODO(phase 4)` comment;
  - `test_bench.py` stops pointing at `arm_bridge/config/arm.yaml`.
- `camera_path_ik`: `ik_node.py`'s default `lens_config` path moves to `arm_config`. Delete
  `camera_path_ik/config/lens.yaml` and update `test_lens.py`.
- `fake_board.py`: `FOCUS_RUN_CURRENT` comes from the config for now (Phase 4 replaces this
  with the current the bridge sends).
- Acceptance: all tests pass, and `grep -rn "arm_bridge.*config.*arm.yaml\|STEPS_PER_MOTOR_REV\|450" src`
  finds nothing relevant.

### Phase 3: the URDF becomes a xacro — DONE 2026-11-22

As built:
- Joint type comes from a `joint_type` lookup property (`xacro:attribute` inside a macro
  doesn't reach the parent `<joint>`); `<limit>` comes from an `arm_limit` macro. The yaml's
  raw min/max are used (for continuous joints too, as before).
- `arm_description_v2` has `robot_description(arm_config_dir=None, path=None)`,
  `xacro_path()` and `load_urdf(path=None)` (renders a `.xacro`, reads a plain file).
- `urdf_path` on ik_node **and arm_bridge** (live jogging, not in the list below) now
  defaults to `''` = the rendered xacro; `describe_arm` takes no argument for the arm.
- Golden test: `arm_description_v2/test/test_xacro.py` against
  `test/fixtures/camera_arm_v2_original.urdf`. It fails on a one-digit origin change.
- arm_description_v2's flake8/pep257 now pass (fixed the old launch-file style errors).
- Also fixed a Phase 2 bug: bridge_node logged an undefined `config_path` at startup.


- In `arm_description_v2/urdf/`, rename `camera_arm_v2.urdf` to `camera_arm_v2.urdf.xacro`.
  Add `<xacro:arg name="arm_config_dir" default="$(find arm_config)/config"/>` and
  `<xacro:property name="cfg" value="${xacro.load_yaml('$(arg arm_config_dir)/arm.yaml')}"/>`.
- For the five arm joints (Theta, Z, R, Yaw, Pitch), set:
  - `type`: `continuous` if `continuous`, else `revolute` or `prismatic` from `kind`;
  - `<limit lower upper>` from `min` and `max`;
  - `velocity` from `max_velocity`;
  - `effort` stays 10.

  Remove the "TEMPORARY: continuous" comments; the yaml flag replaces them.
- A small macro per joint is fine. The kinematics (origins, axes) must not change by a single
  digit.
- Python helper in `arm_description_v2` (it already has a Python module, and it should depend
  on `arm_config`, not the other way round):
  ```python
  from arm_description_v2 import robot_description
  robot_description(arm_config_dir=None) -> str   # runs xacro.process_file(...).toxml()
  ```
  Passing `arm_config_dir` lets source-tree tests render without an install.
- Update every consumer of the plain URDF file:
  - `arm_description_v2/launch/display.launch.py`;
  - `camera_path_ik/launch/preview.launch.py` (it currently reads the file and passes
    `urdf_path` to `ik_node`);
  - `camera_path_ik/camera_path_ik/ik_node.py` (`_default_urdf_path`): switch it to the
    rendered string, keeping a `urdf_path` parameter as an override;
  - `camera_path_ik/test/arms.py` (`REAL_URDF`);
  - `arm_description_v2/setup.py` `data_files`.
- `package.xml`: `arm_description_v2` gets an exec_depend on `xacro` and `arm_config`.
- **Golden check before deleting the old file:** add a test that renders the xacro and
  compares every joint's origin, axis, parent and child, and every link's visual, collision
  and inertial data, against the original `camera_arm_v2.urdf` from `main` (copy it into
  `test/` as a fixture for this). Only type, limits and velocity may differ.
- Do not touch `src/arm_description` (v1) or the SolidWorks export folder.

### Phase 4: protocol v3, so the board gets its config at connect — DONE (code 2026-11-22, proven on the arm by 2026-12-11)

2026-12-11: with v3 proven, the v2 sketch `firmware/arm_firmware/` was deleted and
`arm_bridge`, the fake board and the tests dropped protocol v2 (`SUPPORTED_PROTOCOLS = (3,)`,
no `--proto 2`, no `V2_CAPS`). The notes below describe the state before that.

As built (the user's call: a NEW sketch, not an edit of the working one):
- `firmware/arm_firmware/` (v2, driver table compiled in) is **unchanged**. The v3 work is in
  `firmware/arm_firmware_v3/arm_firmware_v3.ino` (fw 0.6). Both compile with arduino-cli
  (STM32 core 3.0.0, GenF4 F446ZETx, CDCgen); v3 has no warnings with `--warnings all`.
- `arm_bridge` speaks both: `protocol.SUPPORTED_PROTOCOLS = (2, 3)`. With v2 it skips
  DRIVER/COMMIT and logs that the table is compiled in; caps it doesn't report come from
  `protocol.V2_CAPS`. `ArmBridge.caps` / `.proto` hold the HELLO values.
- `ArmConfig.driver_rows()` (arm_config) is the one formatter for DRIVER args, used by the
  bridge and `arm_config_board_lines`.
- fake_board speaks v3 by default, `--proto 2` (or `BoardSim(proto=2)`) for the old sketch.
- arm_bench: `Bench.max_spin_rate` / `min_stall_current` come from the caps; `connect()`
  reconnects once with limits opened to the board's reported `max_rate`.
- ENDSTOPS before COMMIT prints `STOP_0..STOP_7`; STALLSEEK checks FOCUS is on a TMC2209.
- The v3 hardware check list is in `firmware/README.md`.
- Also fixed (was already there): bridge_node's shutdown crashed if the board went away.


**Firmware** (`firmware/arm_firmware/arm_firmware.ino`):
- Delete the `kDrivers` const table and its long motor comments. Keep `kSlotPins`,
  `kEndstopPins`, `kRSense*`, pins, rates and timing. Replace the table with a runtime
  `DriverConfig drivers_[8]` (with the name copied into a `char[8]`), plus `driverCount` and
  `configured`. Every loop over `kDriverCount` uses `driverCount` instead, including the
  step ISR and the enable, dir and endstop helpers.
- `setup()` keeps `makeSafe()`, which disables all 8 slots before anything else, and no longer
  calls `beginDrivers()`. Until the table is committed, no step, dir, CS or UART pin is
  configured.
- New commands (ASCII, same framing; tokens fit `kMaxTokens = 10` with a sequence number):
  - `DRIVER <name> <joint> <slot> <type> <invert> <current_ma> <microsteps>` appends to a
    pending table. `type` is `5160` or `2209`; `invert` is `0` or `1`. Order matters
    (endstops follow the first driver of each joint).
  - `COMMIT <count>` validates the pending table (same rules as the loader, plus "count
    matches"), then runs `beginDrivers()`, sets `configured`, and replies OK.
  - **After the first commit, the table is fixed until reset.** Re-sending an identical table
    (a bridge reconnect) commits OK. A different table is refused with
    `BAD_STATE "driver table differs; reset the board"`. That avoids freeing and reallocating
    driver objects and reassigning pins at runtime.
  - `HELLO` clears an uncommitted pending table, but not a committed one.
- New error `NOT_CONFIGURED`, returned before `NO_LIMITS`. It applies to `LIMITS`, `ENABLE`
  (all forms), `HOME`, `SETPOS`, `SEG`, `GO`, and the bring-up commands `DRIVERS`, `SPIN` and
  `STALLSEEK`. `HELLO`, `STATUS`, `PING`, `INFO`, `ENDSTOPS`, `STOP`, `CLEAR` and `DISABLE`
  always work.
- `HELLO` reply adds the board caps:
  `proto=3 fw=0.6 queue=64 max_rate=40000 max_spin_rate=20000 watchdog_ms=250 min_seg_us=1000 max_seg_us=1000000 min_stall_ma=50 configured=0|1`.
  Enlarge the `extra[80]` buffer. Optionally, HELLO also reports `joints=THETA,Z,R,YAW,PITCH,FOCUS`.
- `kProtocolVersion = 3`; bump `kFirmwareVersion`. Update the `kHelp` text.
- The FOCUS DIAG jumper is physical. Add a firmware comment and a config comment saying that
  moving FOCUS to another slot also means moving the jumper.

**Python:**
- `protocol.py`: `PROTOCOL_VERSION = 3` and `NOT_CONFIGURED`. Keep `JOINTS`,
  `MIN/MAX_SEGMENT_US` and `MAX_LINE` as the contract.
- `bridge.py` `_connect`, in order:
  1. `HELLO`;
  2. check `proto`; check `min_seg_us`, `max_seg_us` (and `joints` if reported) against
     `protocol.py`;
  3. store the caps on the bridge;
  4. one `DRIVER` per driver in config order;
  5. `COMMIT n`;
  6. `LIMITS` per joint (continuous joints get ±`WIDE_STEPS`);
  7. keep the existing `max_rate` check.

  A `BAD_STATE` on COMMIT gives a clear log message: the board has a different table and
  needs a reset.
- `fake_board.py`: implement `DRIVER` and `COMMIT` with the same rules, `NOT_CONFIGURED`,
  and the new HELLO fields. Drop `FOCUS_RUN_CURRENT`; use the committed FOCUS current. Keep
  `FIRMWARE` in step with the real firmware version.
- `bench.py` and `stall.py`: `BOARD_MAX_RATE`, `MAX_RATE` (spin) and `MIN_CURRENT` come from
  the bridge's stored HELLO caps.
- Tests (`test_bridge.py`, `test_bench.py`):
  - the connect sequence against the fake board;
  - `NOT_CONFIGURED` before COMMIT;
  - a reconnect with an identical table works; a different table is refused;
  - validation errors (duplicate slot, a joint with no driver, bad microsteps).
- **Hardware check** (report results in the PR):
  1. flash the board;
  2. send `HELLO` by hand and see `configured=0`; `ENABLE` gives `NOT_CONFIGURED`;
  3. paste `arm_config_board_lines` output; `DRIVERS` lists every driver `ok`;
  4. `SPIN` each joint a little;
  5. `ENDSTOPS` still maps the Z switch to Z1's slot;
  6. start `arm_bridge`: it connects and configures;
  7. kill and restart it: it reconnects without a reset;
  8. reset the board: the bridge reconfigures.

### Phase 5: one module for topic names — DONE 2026-11-22

As built:
- The module is `camera_path_topics` (its own package name, installed by
  camera_path_interfaces with `ament_python_install_package`): `import camera_path_topics as
  topics`, then `topics.TABLE`, `topics.ARM_STATUS`, `topics.arm_trigger('home')`, ...
- Also covers arm_teleop (`/joy`, `/arm/jog`, `/arm/status`, `/arm_teleop/locked`), the
  preview launch's `/preview/joint_states` remap, and the two node parameter services.
- Nodes keep their local constant names (`TABLE_TOPIC = topics.TABLE`) so the code reads
  the same. RViz configs (`*.rviz`) still name topics themselves.
- Checked at runtime: arm_bridge, ik_node and teleop advertise the same names as before.


- `camera_path_interfaces` is ament_cmake. Add a Python package to it with
  `ament_cmake_python` (`ament_python_install_package(camera_path_interfaces_py)`, or a
  similar name that doesn't clash with the generated message module), with a `topics.py`
  holding every `/camera_path/*`, `/arm/*` and `/joint_states` name and every service name.
- Replace the literals in `ik_node.py`, `path_panel.py`, `path_node.py`, `jog_panel.py` and
  `bridge_node.py`. All of them already depend on `camera_path_interfaces`.
- Acceptance: `grep -rn "'/camera_path\|'/arm/" src --include=*.py` only hits `topics.py`
  (and tests, if any).

### Phase 6: docs and comments — DONE 2026-12-11

As built: the decision is D-39 (D-38 was already taken by Z/R stall homing). New READMEs:
`src/arm_config/README.md` and `src/arm_teleop/README.md`.


- `docs/control_system_decisions.md`:
  - add **D-38: one source of truth for hardware config** (`arm_config`; URDF limits from the
    yaml; driver table and limits sent at connect; slots in config);
  - update D-06's consequences (the board now also gets its driver table at connect);
  - replace the D-14 motor table with a pointer to `arm_config/config/arm.yaml`;
  - fix D-37's "every driver" wording so it points to the config.
- Cut the motor-spec comment blocks in the firmware (done in Phase 4) and in any README down
  to one line pointing at `arm_config/config/arm.yaml`.
- Update `src/arm_bridge/README.md`, `src/arm_bench/README.md`, `src/arm_bench/HOW_TO_RUN.txt`,
  `firmware/README.md` and `docs/board_setup_guide.md` wherever they mention
  `arm_bridge/config/arm.yaml`, the `kDrivers` table, or reflashing to change current or
  microsteps.
- Add `src/arm_config/README.md`: what's in the yaml, how steps_per_unit is computed, how to
  check a change (`arm_config_show`), and what needs a board reset (any driver-table change).

## 6. Things to flag, not fix

- **FOCUS at 1000 mA** is above the NEMA 14's 0.6 A rating (per the old comment). It was
  decided as 1000 (decision 9); keep it, but put that note in the config comment.
- The Z/R belt is a guess; the lens gear tooth count is an
  estimate. They stay marked `GUESS` / `ESTIMATED` in the yaml.
- Theta, Yaw and Pitch being continuous is temporary (decision 8).
- The Pitch joint has two motors on one driver (current is split if they're wired in
  parallel). Unchanged by this work; keep the comment.

## 7. Done when

- Changing a microstep count, current, slot, gear ratio or limit means editing **only**
  `src/arm_config/config/arm.yaml`, then restarting `arm_bridge` (and resetting the board for
  driver-table changes). No reflashing, and no other file changes.
- The rendered URDF's limits, the IK's limits and the board's limits all come from the same
  numbers.
- `colcon test` passes, and the Phase 4 hardware check has been run.
