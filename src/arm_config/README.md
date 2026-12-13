# arm_config

The arm's hardware config, in one place: the motors, drivers, slots, limits, speeds,
transmissions, homing and the lens. Everything else reads these files. The numbers
themselves live in the yaml, not here.

## Files

| File | What it is |
|---|---|
| `config/arm.yaml` | Joints, drivers, limits, homing, and live jogging's camera limits. |
| `config/lens.yaml` | The lens focus model (`ik_node` turns camera distance into a focus ring angle with it). |
| `arm_config/__init__.py` | The loader and checks. No ROS imports. |
| `arm_config/cli.py` | The two console scripts. |
| `test/test_arm_config.py` | The package tests. |

## arm.yaml

Top level:

| Key | Meaning |
|---|---|
| `full_steps_per_rev` | Full steps per motor turn (the motors are 1.8 deg). |
| `lens` | The lens file, relative to `config/`. |
| `jog:` | Live jogging limits on the camera: `lateral`, `z`, `pan`, `tilt`, `focus`, each with `speed` and `accel`. No section means no live jogging. |
| `joints:` | A mapping keyed by board name, in board order (`THETA Z R YAW PITCH FOCUS`). The order must match `arm_bridge`'s `protocol.JOINTS`. |

Per joint:

| Key | Meaning |
|---|---|
| `urdf_name` | The joint's name in the URDF and on `/joint_states`. |
| `kind` | `revolute` (rad), `prismatic` (m) or `focus` (rad of the lens ring). |
| `continuous` | `true`: no angle limits. See the notes below. |
| `min`, `max` | Soft limits, in the joint's unit. `FOCUS` has `limits_from_lens: true` instead: 0 to the lens's `throw_deg`. |
| `home` | The joint position the board calls step 0. |
| `max_velocity`, `max_accel` | Limits for paths and jogging. `max_velocity` is also the URDF velocity. |
| `microsteps` | A power of two, 1 to 256. Every driver on the joint uses it. |
| `transmission` | `{reduction: k}`, `{motor_teeth, joint_teeth}` (rad) or `{belt_pitch_mm, pulley_teeth}` (m). |
| `steps_per_unit` | Optional. Overrides the computed value and logs a warning. |
| `drivers` | A list of `{name, slot, type, run_current_ma, invert_dir}`. `type` is `TMC5160` or `TMC2209`. Every driver on a joint takes the same current. The first driver's slot carries the joint's endstop. |
| `homing` | Optional homing block. `method: stall` (the default; `Z`, `R`, `FOCUS`) finds a hard stop by StallGuard; `method: gate` (`THETA`, `YAW`, `PITCH`, D-40) finds where an optical gate trips (`gate_at`, `flag_width`, no StallGuard keys). See the keys in the yaml's header comment. |

The yaml's header comment describes every key in more detail, including the homing block.

One top-level key goes with gate homing: `gate_blocked_reads: 1` (or 0), what a gate's pin
reads with its slot blocked (`ENDSTOPS` on the board). It is one setting for every gate,
since they are the same part; the default is 1.

`lens.yaml`:

| Key | Meaning |
|---|---|
| `name` | Shown by `arm_config_show`. |
| `model` | `ideal` (two numbers) or `table` (measured `points`). |
| `throw_deg` | Ring travel from the infinity stop to the close stop. FOCUS's limits come from it. |
| `min_focus_m` | Closest focus distance (`ideal` model). |
| `sensor_offset_m` | Added to the camera-to-subject distance: sensor to the camera point, along the lens axis. |
| `points` | `[distance_m, ring_angle_deg]` pairs for the `table` model. `.inf` is the infinity stop. |

## steps_per_unit

Computed in `steps_per_unit()` in `arm_config/__init__.py`:

```
steps per turn = full_steps_per_rev x microsteps

reduction:            steps per turn x reduction / (2 pi)              (rad)
motor_teeth/joint:    steps per turn x joint_teeth / motor_teeth / (2 pi)  (rad)
belt_pitch_mm/pulley: steps per turn / (belt_pitch_mm x pulley_teeth / 1000)  (m)
```

A joint's `steps_per_unit:` key, if present, replaces this value. Positions go to steps as
`round((value - home) x steps_per_unit)`. A continuous joint's board limits are `home` plus or
minus 200,000,000 steps; its yaml `min`/`max` are kept as `limit_min`/`limit_max`.

## Who reads it

| Reader | What it takes |
|---|---|
| `arm_description_v2`, `camera_arm_v2.urdf.xacro` | Each joint's type (`continuous` or `kind`), `min`/`max` and `max_velocity`. Rendered when a launch starts. |
| `camera_path_ik`, `ik_node` | The URDF (through `arm_description_v2`), and `lens.yaml` through `arm_config.lens_path()`, read once at startup. |
| `arm_bridge`, `bridge_node` | `arm.yaml`, read at startup. On every connect it sends the driver table (`DRIVER` per driver, then `COMMIT`), `LIMITS` for each joint, and `HOMECFG` plus `HOMESG` or `HOMEGATE` for joints with homing. `jog:` feeds live jogging. |
| `arm_bench` | `arm.yaml` through `arm_bridge`'s `load_config()` (its `--config` option defaults to the installed file). |
| `fake_board` | Nothing of its own. It takes the table and limits over the protocol from `arm_bridge`, the same as the real board. |


## Python API

```python
from arm_config import load, lens_path, default_path, ConfigError, WIDE_STEPS

cfg = load()                           # installed arm.yaml, else the source tree's
cfg = load(path, board_joints=('THETA', 'Z', 'R', 'YAW', 'PITCH', 'FOCUS'))

j = cfg.joint('Z')                     # board name or URDF name
j.steps_per_unit, j.min, j.max, j.limit_min, j.limit_max, j.continuous, j.drivers
j.to_steps(x), j.to_units(s), j.step_limits(), j.max_rate()
j.homing                               # None if the joint has no homing
j.homing_requests()                    # [('HOMECFG', args), ('HOMESG' or 'HOMEGATE', args)]
j.homecfg_args(), j.homesg_args(), j.homegate_args()   # each alone; None if not that method
cfg.driver_rows()                      # the DRIVER arguments, in table order
cfg.jog                                # None if there is no jog: section
cfg.lens                               # lens.yaml as a dict
```

`load()` raises `ConfigError` (a `ValueError`) with the joint's name in the message.
`ConfigError` also covers the checks: slots 0 to 7 and used once, driver names unique,
run current inside the range for the driver type, homing settings that can't work.

## Console scripts

Both take an optional path to a yaml. Without one they read the installed copy.

`ros2 run arm_config arm_config_show [arm.yaml]` prints each joint's `steps_per_unit`,
microsteps, transmission, limits in units and in steps, home, speeds, `max_rate`, drivers,
the homing summary with its `HOMECFG` and `HOMESG` or `HOMEGATE` lines, `gate_blocked_reads`,
and the jog limits. Use it to check
a change by eye.

`ros2 run arm_config arm_config_board_lines [arm.yaml]` prints the `DRIVER`, `COMMIT`,
`LIMITS`, `HOMECFG` and `HOMESG`/`HOMEGATE` requests with `-` as the sequence number. Paste them into
a serial terminal connected to the board, before driving it by hand. The board answers each
with `- OK`.

## Making a change

1. Edit `src/arm_config/config/arm.yaml` (or `lens.yaml`). No other file.
2. Check it:
   `ros2 run arm_config arm_config_show src/arm_config/config/arm.yaml`. This reads the
   source file, so no rebuild is needed for the check. A bad value fails here with the joint
   named.
3. Run the tests: `cd src/arm_config && python3 -m pytest test`. They pin several of today's
   values (steps per unit, driver order, homing steps), so a deliberate change to one of
   those means updating the test too.
4. Rebuild if you need the installed copy to change. `setup.py` installs `config/arm.yaml`
   and `config/lens.yaml` into `share/arm_config/config/`, and `load()` reads that copy
   first. A normal build copies the files, so run `colcon build --packages-select arm_config`.
   A build with `--symlink-install` links them to the source, so edits show at once. This
   workspace's install is symlinked to the source.
5. Restart `arm_bridge` (the launch that starts it). The bridge reads the yaml at startup.
6. A change to the driver table (`slot`, `type`, `run_current_ma`, `microsteps`,
   `invert_dir`) also needs a board reset. After the first `COMMIT`, the board keeps its
   table until reset. A different table gets `BAD_STATE` ("driver table differs; reset the
   board"). This is in `arm_firmware_v3.ino` (`Protocol::cmdCommit`), in `fake_board.py`
   (`_cmd_commit`), and in `bridge.py` (`_send_driver_table` raises `LinkError` with the same
   advice). An identical table on reconnect is accepted.

Limits (`min`, `max`, `max_velocity`, `max_accel`, homing) take effect when `arm_bridge`
reconnects, because `LIMITS` are sent on every connect. The URDF and the IK limits update at
the next launch, and so does `lens.yaml`, which `ik_node` reads once at startup.

## Notes

- `Theta`, `Yaw` and `Pitch` are `continuous: true` for now. This is temporary. To put a
  limit back, set `continuous: false` on that joint. Its `min` and `max` then apply.
- Values marked `GUESS`, `ESTIMATED` or `MEASURE` in the yaml comments are not measured
  yet. `Z`'s and `R`'s belts, the lens gear's tooth count, `Z`'s `stop_at` and the gates'
  `gate_at` are among them.
- `FOCUS` runs at 1000 mA. Its NEMA 14 is rated 0.6 A. The yaml's `FOCUS` comment says so
  and says the value was kept on purpose.
- `FOCUS`'s DIAG jumper is on the board, not in the config. `FOCUS` is on Driver1 (slot 1)
  now. Moving it to another slot also means moving that jumper.
- Stall homing needs TMC5160 drivers on the joint, or a single TMC2209 (`load()` checks this).
  Gate homing works with any driver, and has no blind-distance check.
- `THETA`, `YAW` and `PITCH` home to optical gates. Their `gate_at` is 0 until the
  calibration tool measures it, and their speeds and `flag_width` are guesses.
- `Pitch` is one driver. The CAD has two pitch motors; if both are wired to it in parallel,
  each gets half the current (the yaml's `PITCH` comment).
