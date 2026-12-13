# arm_bridge

The link between ROS and the arm's Octopus (STM32F446) firmware (decisions D-04 to D-09 in
`docs/control_system_decisions.md`; the serial protocol is section 4 there).

- `arm_bridge` (node): connects to the board, configures it, runs paths and live jog
  requests, and publishes the board's position on `/joint_states` and its state on
  `/arm/status`.
- `fake_board`: a pretend board on a pseudo-terminal, so everything can be tested with no
  hardware.

The board runs `firmware/arm_firmware_v3`. arm_bridge speaks protocol v3 only
(`protocol.SUPPORTED_PROTOCOLS`).

| File | What it is |
|---|---|
| `arm_bridge/bridge_node.py` | The ROS node `arm_bridge`: parameters, topics, services. |
| `arm_bridge/bridge.py` | The logic, without ROS: connecting, streaming, commands, homing, jogging. |
| `arm_bridge/planner.py` | Joint units to steps, and a timed path to board segments. |
| `arm_bridge/protocol.py` | Formatting and parsing of the protocol lines (shared with the fake board). |
| `arm_bridge/link.py` | The serial port: one request, one reply (stop-and-wait). |
| `arm_bridge/jog.py` | Live-jog maths: camera velocity requests to joint targets. |
| `arm_bridge/fake_board.py` | The fake board (`fake_board` console script). |
| `arm_bridge/fake_homing.py` | The fake board's homing simulation: stall (`HomingSim`) and optical gate (`GateSim`). |

The joint config is read from `arm_config` (see [Config](#config)).

## Try it without hardware

```
ros2 launch camera_path_ik preview.launch.py arm:=fake
```

The **Arm bar** appears at the top of the editor. Then:

1. **Motors on**.
2. **Home ▾** homes one joint at a time: the joints that have a `homing:` block (all six in
   arm.yaml), Z, R and Focus by a simulated stall, Theta, Yaw and Pitch by a simulated
   optical gate. Or **Set home here** (Arm ▾) to skip homing
   and treat the arm as already at home.
3. **Run on arm**: the arm moves to the path's start, then plays the path. The solid arm in
   RViz is the board's position; the see-through ghost is the preview (Play / slider).
4. **Stop** (or Esc) stops it at any time.

The speed dropdown applies to the next Run.

## Manual jogging

**Joint jogging** (Arm ▾ menu) opens the Manual Jogging window, for moving one joint at a time:
-/+ by a chosen step, or Go to a position, at 10–100 % of the joint's speed limits. It shows
each joint's position, the board's raw step count, and its limits; **Copy positions** puts
the joint values on the clipboard. For bench testing (directions, steps per unit, limits)
and planning, not for paths.

## Starting it

Normally it is started by the preview launch in `camera_path_ik`:

```
ros2 launch camera_path_ik preview.launch.py                  # start-up window asks which arm
ros2 launch camera_path_ik preview.launch.py arm:=fake        # simulated arm, no window
ros2 launch camera_path_ik preview.launch.py arm:=serial port:=/dev/ttyACM0
ros2 launch camera_path_ik preview.launch.py arm:=none        # simulator only
```

`arm:=` takes `ask` (the default, the window), `none`, `fake` or `serial`. `port` (default
`/dev/octopus`) is used with `serial`; `fake` runs `fake_board` on `/tmp/fake_octopus` and
points arm_bridge at it. `tab:=controller` opens the editor's Controller tab first.

With the real board, home the joints that can home (Z, R, Focus) from **Home ▾**, and place
Theta, Yaw and Pitch at their home positions by hand, then **Set home here**. Run needs every
joint known (homed or set).

## Connecting to the board

`_connect` in `bridge.py` runs on every connect. It retries about once a second while the
port is missing, and logs a failure once, not every second. In order:

1. `HELLO`: the board must report protocol 3, every cap (`queue`, `max_rate`,
   `max_spin_rate`, `watchdog_ms`, `min_seg_us`, `max_seg_us`, `min_stall_ma`), the segment
   limits that `protocol.py` says, and the joint order `protocol.JOINTS`.
2. The driver table: `DRIVER` for each driver row, then `COMMIT n`. A board that already has
   a different committed table refuses with `BAD_STATE`, and arm_bridge logs that the board
   needs a reset.
3. `LIMITS` for each joint (steps and top speed). A joint whose top speed is above the
   board's `max_rate` is refused. Continuous joints get very wide limits (see arm_config).
4. Homing: `HOMECFG`, then `HOMESG` (stall) or `HOMEGATE` (gate, with arm.yaml's
   `gate_blocked_reads`), for each joint with a `homing:` block whose method `HELLO`'s
   `homing=` lists (firmware 0.9: `stall,gate`; 0.8 and older: `stall`). A joint the
   firmware can't home is logged ("flash the current firmware") and left out of the Home
   menu; it needs **Set home here**.

A failure at any step closes the port. The protocol itself is in section 4 of
`docs/control_system_decisions.md`; `protocol.py` is its code.

Limits and homing settings are sent on every connect, so an `arm.yaml` change takes effect
after arm_bridge restarts. A change to the driver table also needs a board reset.

## The node

`bridge_node.py` declares these parameters (set them with `-p` or a launch file):

| Parameter | Default | Meaning |
|---|---|---|
| `port` | `/dev/octopus` | Serial port of the board (the fake board's link, or `/dev/ttyACM0`). |
| `config` | `''` | An `arm.yaml` to use instead of arm_config's. `''` = arm_config's. |
| `urdf_path` | `''` | The URDF for live jogging. `''` = the rendered xacro from arm_description_v2. |
| `poll_period` | `0.02` | s per serial cycle (streaming, STATUS, events). |
| `jog_lookahead` | `0.06` | s of jog kept queued on the board. |
| `jog_timeout` | `0.15` | s after which a jog request that is not refreshed counts as all zeros. |

Topics (`camera_path_topics` names them):

| Topic | Type | Use |
|---|---|---|
| `/camera_path/trajectory` | `trajectory_msgs/JointTrajectory` (subscribed, latched) | The path from camera_path_ik. The latest one is kept until the next. |
| `/arm/jog` | `camera_path_interfaces/JogCommand` (subscribed) | Live jog requests from arm_teleop. Used only while jog is on. |
| `/joint_states` | `sensor_msgs/JointState` (published) | The board's position, with URDF joint names. Every poll while connected. |
| `/arm/status` | `camera_path_interfaces/ArmStatus` (published) | The board's state for the editor: about 10 Hz. Joint names, positions, step counts, limits, found and homeable joints. |

Services (`camera_path_topics` names them):

| Service | Type | Use |
|---|---|---|
| `/arm/run` | `std_srvs/Trigger` | Run the latest path: move to its first point, then follow it. |
| `/arm/stop` | `std_srvs/Trigger` | Stop now. |
| `/arm/clear` | `std_srvs/Trigger` | Clear a board fault. |
| `/arm/assume_homed` | `std_srvs/Trigger` | Set home here: tell the board the arm is at home, without moving. Joints that homing found keep their position; the others are set to 0. |
| `/arm/enable` | `std_srvs/SetBool` | Motors on (sends `DRIVERS`, then `ENABLE`) or off (`DISABLE`). |
| `/arm/jog_enable` | `std_srvs/SetBool` | Live jogging on or off. Off at startup. |
| `/arm/home_joint` | `camera_path_interfaces/HomeJoint` | Home one joint by its `homing:` block. The joint is a URDF name from `ArmStatus.homeable`. |
| `/arm/move_joint` | `camera_path_interfaces/MoveJoint` | Move one joint (manual jogging). Absolute or relative, at a fraction of its speed limits. |

`/arm/run` and `/arm/move_joint` are refused unless the board is connected, live jogging is
off, nothing is moving, the board is IDLE, the motors are on and the arm is homed. Each
refusal says which condition failed.

## Live jogging

Live jogging moves the arm from a live stick (arm_teleop's `/arm/jog`), not from a path.

- Turn it on with `/arm/jog_enable`. It starts off, and it refuses to turn on while a path is
  running, or if the arm geometry or the `jog:` section can't be loaded.
- Each request is six values, -1 to 1: `vx`, `vy`, `vz` (base frame), `yaw_rate`,
  `pitch_rate` and `focus_rate`. A request older than `jog_timeout` counts as all zeros.
- `jog.py` turns the request into joint targets, one board segment (20 ms) at a time, and
  keeps about `jog_lookahead` of segments queued. The limits are the camera's: the `jog:`
  section of `arm.yaml` (`lateral`, `z`, `pan`, `tilt`, `focus`, each with `speed` and
  `accel`). The arm geometry comes from the URDF (`urdf_path`) through camera_path_ik's
  `ArmModel`.
- A jog starts only with the arm idle, enabled and homed, after the stick has been at rest.
  Releasing the stick ends the jog. A board underrun or a silent PC stops it, with a message.
- If the jog can't load (no `jog:` section, or no URDF geometry), the node logs
  `Live jogging unavailable` and everything else still works.

## Homing

Joints with a `homing:` block in arm.yaml find their own position. Z, R and FOCUS home by
stall detection: the board drives the joint into its hard stop until StallGuard reports the
stall. Theta, Yaw and Pitch home to optical gates (D-40): Theta and Yaw clockwise seen from
the top, Pitch camera down, until the gate trips. Only the joints with a `homing:` block (and
a method the firmware offers) are listed as homeable in `ArmStatus`.

- **Home ▾** (or `/arm/home_joint`) homes one joint. The call returns at once; the result
  comes as the status message (`HOMED` or `FAULT` from the board). It needs motors on, jog
  off, and nothing moving.
- Joints without homing (none in the default config) are placed by hand, then **Set home
  here** (`/arm/assume_homed`) sends `SETPOS`. So are joints the firmware can't home. A joint
  that homing found keeps its homed position.
- The sequences (first search, touches, back-off) and the values are in `arm.yaml`'s header
  comment. Tune stall homing in arm_bench's Homing tab. Gate homing has no StallGuard tuning;
  set `gate_blocked_reads` with `ENDSTOPS` first (firmware/README.md, "Gate homing").
- A failed gate homing says why: "the gate never cleared" (usually `gate_blocked_reads` is
  wrong) or "the gate never tripped".

## Fake board

`fake_board` is a pretend Octopus board on a pseudo-terminal. It speaks protocol v3 from
`protocol.py`, the way `firmware/arm_firmware_v3` does:

- Until a driver table is committed, the commands that need one (`LIMITS`, `ENABLE`,
  `HOMECFG`, `HOMESG`, `HOMEGATE`, `HOME`, `SETPOS`, `SEG`, `GO`) get `NOT_CONFIGURED`. A different table
  after the first commit is refused with `BAD_STATE`, the same as the firmware. `DRIVERS` is
  not known to it (`BAD_CMD`), and the bridge accepts that.
- It enforces `LIMITS`, `ENABLE`, the segment queue, `GO`/`END`, `STOP` with a ramp-down, and
  the watchdog. It does not simulate missed steps or driver faults.
- Homing: `HOMECFG`, `HOMESG` and `HOME <joint> [TRACE]` work for each joint that has a
  `HOMECFG` and `HOMESG`. Each joint has a pretend hard stop at its `HOMECFG` stop position.
  `fake_homing.py` simulates the moves and the StallGuard readings: a load that rises before
  the stop, and made-up noise. Each homing move runs at its configured rate, with no ramps.
  Its physics are invented, so use it to check the flow, not to tune values.
- Gate homing: after `HOMEGATE`, `HOME <joint>` homes to a pretend optical gate at the
  `HOMECFG` stop position, with a tab that blocks it for half the `clearance`
  (`flag_width`) on the homing direction's side. The pin reads `gate_level` (1 by default)
  with the tab in it, so a `HOMEGATE` with the other polarity fails like the real board
  (`gate_stuck` starting off the tab, `gate_wide` starting on it). There is one tab, not one
  per turn, unless `gate_periods` says how many steps a turn is. Each trip runs on for the
  slow-down distance, as the firmware does.
- Pretend world for arm_bench's calibration: `fake_board` (the command) reads arm.yaml
  (`--config`, `none` for neither) and gives each stall joint a far hard stop a little past
  its limit on the side away from its homing stop (`far_stops`), and each continuous gate
  joint a tab every turn (`gate_periods`). BoardSim() itself has neither.

Run it:

```
ros2 run arm_bridge fake_board                    # link at /tmp/fake_octopus
ros2 run arm_bridge fake_board --link /tmp/other  # another link path
```

| Option | Default | Meaning |
|---|---|---|
| `--link` | `/tmp/fake_octopus` | Path of the symlink to the pseudo-terminal. It is removed on exit. |

ROS arguments (`--ros-args ...`) are ignored. The program prints the pseudo-terminal it
created. Point arm_bridge's `port` at the link.

To type to it by hand:

```
picocom /tmp/fake_octopus               # or /dev/ttyACM0 for the real board
```

Type `HELLO`, `STATUS`, `PING`... (sequence numbers are optional when typing).

## Config

The joint config (steps per unit, home position, soft limits, speed and acceleration limits,
drivers, homing, live-jog limits) comes from the `arm_config` package's `config/arm.yaml`. See
`src/arm_config/README.md`. With no `config` parameter, arm_bridge uses the installed copy,
else the source tree's. Set `config` to read another file.

A path that is too fast for a joint, or outside its limits, is refused with a message saying
which point and joint.

`FOCUS` is the lens focus ring (`Focus` in the trajectory, from camera_path_ik's lens model).
Its unit is rad of the *ring*. Its limits are 0 to the lens's `throw_deg` (`lens.yaml`).

## Tests

```
cd src/arm_bridge && python3 -m pytest test
```

- `test/test_bridge.py`: the protocol, the bridge's connect sequence (including a board that
  refuses the table), streaming and stops, homing, and live jogging. The bridge tests run
  it against the fake board over a real pseudo-terminal.
- `test/test_jog.py`: the live-jog maths on the real arm's URDF and `arm.yaml`. It is skipped
  when camera_path_ik or arm_description_v2 is not importable.
