# arm_teleop

Live jogging: a game controller (or the keyboard pad) drives the arm in the camera
frame. `arm_teleop` turns the pad's readings into jog requests on `/arm/jog`, and
`arm_bridge` turns those into joint motion. The design is in
`docs/controller_jog_plan.md`.

## Executables

| Executable | What it does | When it runs |
|---|---|---|
| `teleop` | Reads `/joy` or `/joy/keyboard` (whichever input is selected), applies the mapping and the B lock, publishes `/arm/jog` at 50 Hz. | Always, with an arm (`preview.launch.py`). |
| `xinput_pad` | Reads the Xbox controller through Windows XInput and publishes `/joy`. | On WSL, with an arm. WSL's kernel has no `xpad` driver, so `joy_node` can't see the pad. |
| `keyboard_pad` | A window that publishes `/joy/keyboard` from the keyboard. Stands in for the pad. | Testing without a pad. Also embedded in the editor's Controller tab. |

`xinput_pad` starts a PowerShell loop on Windows through WSL interop (nothing to install).
It polls `XInputGetState` about every 5 ms and prints one line per poll. The node turns the
latest reading into `sensor_msgs/Joy` at 50 Hz, in `joy_node`'s SDL layout, so `xbox.yaml`
works unchanged. While no controller is connected it publishes nothing, and `teleop` locks
after `timeout`. Off WSL, `preview.launch.py` runs `joy_node` instead.

`keyboard_pad` publishes the keys in the same layout, with trigger and button numbers from
`xbox.yaml`. The keys are listed in the module docstring of `keyboard_pad.py`. Keys work only
while the pad has focus.

## Mapping

From `config/xbox.yaml` (`mapping.py` applies it). Axes and buttons are `joy_node`'s
numbers.

| Control | Axis / button | Jog output | Direction |
|---|---|---|---|
| Left stick X | axis 0, sign -1 | `vx` (wrist, base frame) | stick right = +x |
| Left stick Y | axis 1, sign 1 | `vy` (wrist, base frame) | stick up = +y |
| Right stick X | axis 2, sign 1 | `yaw_rate` (camera heading, pan) | stick left = counterclockwise |
| Right stick Y | axis 3, sign 1 | `pitch_rate` (tilt) | stick up = Pitch + |
| RT | axis 5 | `vz` (camera up) | pull = up |
| LT | axis 4 | `vz` (camera down) | pull = down |
| LB | button 9 | `focus_rate` | toward infinity |
| RB | button 10 | `focus_rate` | toward close focus |
| B | button 1 | lock toggle | see below |

Each output is -1..1, a fraction of that axis's full jog speed. arm_bridge applies the
speed and acceleration limits (see the end of this file).

**Lock.** Starts locked. B locks at once (zeros are sent, and the arm stops with its
accel limits). B unlocks only when every stick, trigger and focus button is back at rest,
so the arm can't jump when B is pressed. The node also locks when:

- `/joy` (or `/joy/keyboard`) goes quiet for `timeout` (0.15 s);
- Jog is switched on (`/arm/status` `jog_enabled` goes from off to on);
- the input is switched.

A trigger is ignored until it has been seen at rest once. Otherwise a half-pressed reading
at start-up would move Z by itself.

## Deadzones

Both are in `config/xbox.yaml`.

- `deadzone: 0.25` (sticks). Readings with `|v| < 0.25` are 0. Above that, the output rises
  from 0 at the edge to 1 at full travel: `(|v| - 0.25) / 0.75`, with the sign kept. There is
  no jump at the edge. The value is high because this pad's right stick rests at about 0.17.
- `trigger_deadzone: 0.05` (triggers). The trigger's pressed fraction is
  `(rest - raw) / (rest - full)`, clamped to 0..1, then rescaled the same way with 0.05.

## Topics

| Topic | Type | Direction | Used by |
|---|---|---|---|
| `/joy` | `sensor_msgs/Joy` | in | `teleop` (controller input) |
| `/joy/keyboard` | `sensor_msgs/Joy` | in | `teleop` (keyboard input) |
| `/arm/status` | `ArmStatus` | in | `teleop` (locks on Jog on), `keyboard_pad` (status text) |
| `/arm_teleop/input` | `std_msgs/String`, latched | in | `teleop`: `controller` or `keyboard` |
| `/arm/jog` | `JogCommand` | out | `teleop` -> `arm_bridge` |
| `/arm_teleop/locked` | `std_msgs/Bool`, latched | out | `keyboard_pad`, the editor's Controller tab |
| `/joy` | `sensor_msgs/Joy` | out | `xinput_pad` |
| `/joy/keyboard` | `sensor_msgs/Joy` | out | `keyboard_pad` |

Names come from `camera_path_topics` (`camera_path_interfaces`).

**Parameters.**

| Node | Parameter | Default | Meaning |
|---|---|---|---|
| `teleop` | `mapping` | `share/arm_teleop/config/xbox.yaml` | Mapping file. |
| `teleop` | `rate` | `50.0` | Hz for `/arm/jog`. |
| `teleop` | `input` | `controller` | Starting input. `/arm_teleop/input` overrides it. |
| `keyboard_pad` | `mapping` | `share/arm_teleop/config/xbox.yaml` | Mapping file. |
| `xinput_pad` | `slot` | `-1` | XInput slot (0-3). `-1` is the first connected controller. |
| `xinput_pad` | `powershell` | `powershell.exe` | Executable that runs the Windows reader. |

## Running it

The normal way is the editor, through the launch file:

```bash
ros2 launch camera_path_ik preview.launch.py
```

The start-up window picks the arm (Simulator only, Simulated arm, or Real arm). With an
arm, the launch starts `arm_bridge`, `teleop`, and either `xinput_pad` (on WSL) or
`joy_node`. To skip the window, give `arm:=fake` (simulated arm) or `arm:=serial port:=...`
(the real arm). Add `tab:=controller` to open the Controller tab first.

**The input is chosen in the editor's Controller tab**, with two radio buttons:
**Xbox controller** or **Simulated (keyboard)**. The choice is saved and sent on
`/arm_teleop/input` when the editor starts and on each click. The launch file has no
argument for it.

To jog, the Controller tab shows a checklist. In order:

1. Motors on (Arm bar) and homed.
2. Jog on. Jog turns on while the Controller tab is open and off when you leave it.
3. The input connected (the Xbox pad, or click the keyboard pad to give it the keys).
4. Press B to unlock.

Jogging needs the `jog:` section of `arm.yaml`. Without it, jogging is unavailable.

To run one node by itself, for example while testing the mapping:

```bash
ros2 run arm_teleop xinput_pad
ros2 run arm_teleop keyboard_pad
ros2 run arm_teleop teleop
```

`keyboard_pad` on its own publishes `keyboard` on `/arm_teleop/input` when it starts, so
it switches `teleop` away from the editor's choice.

## Where the speed limits are

Jog speed and acceleration are in `src/arm_config/config/arm.yaml`, in the top-level `jog:`
block (not in this package): `lateral` (the wrist in the base x/y plane) and `z` in m/s and
m/s², `pan`, `tilt` and `focus` in rad/s and rad/s², each as `{speed, accel}`.

`arm_config/__init__.py` (`_jog`) reads the block. `arm_bridge/jog.py` applies it each
20 ms step, along with the joints' `max_velocity` and `max_accel`.
