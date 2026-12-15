# Control System Decisions

The decision log for the arm's motor control: the microcontroller firmware, the
motor drivers and power, and the ROS bridge that connects them to `camera_path_ik`.

**How to use this file**

- Every decision gets an ID (`D-##`) and a status:
  - **Decided**: agreed; build on it.
  - **Proposed**: recommended, waiting for team sign-off.
  - **Open**: not decided yet; see the notes for options.
- Don't delete a decision that changes. Mark it **Superseded by D-##** and add the new one,
  so we keep the history of *why*.
- Items marked **⚠ Verify** are facts about the hardware we believe are true but must check
  against the BTT Octopus Pro manual / pinout or the driver datasheet before relying on them.
- Add a line to the [Change log](#change-log) whenever you edit this file.

---

## 1. System overview

```
camera_path_editor ──PathTable──> camera_path_ik (IK + playback)
                                        │ joint commands (rad / m)
                                        ▼
                                  arm_bridge (ROS 2 node, Python, src/)
                                        │ USB serial: driver table and limits at connect,
                                        │ then timed move segments (steps)
                                        ▼
                       Octopus (STM32F446) firmware (firmware/arm_firmware_v3/)
                                        │ STEP/DIR + SPI/UART driver config
                                        ▼
                     7 drivers ──> stepper motors (Theta, Z1, Z2, R, Yaw, Pitch, Focus)
                                        │
                                        ▼ actual step positions reported back
                                  arm_bridge ──/joint_states──> robot_state_publisher ──> RViz
```

`arm_config` (`src/arm_config/config/arm.yaml`, `lens.yaml`) is the one copy of the hardware
config. The URDF, `camera_path_ik`, and `arm_bridge` read it on the PC, and `arm_bridge` sends
the driver table to the board when it connects (D-39).

The PC does all the "smart" work (paths, IK, timing). The board only executes timed joint
moves safely: step generation, driver setup, homing, limits, stopping.

## 2. Repository layout

```
capstone_ws/
├── docs/                       <- this file and other design docs
├── firmware/                   <- Arduino sketch for the Octopus (not built by colcon)
│   └── arm_firmware_v3/        <- the board firmware, protocol v3
└── src/                        <- ROS 2 packages (built by colcon)
    ├── arm_bench/              <- bench motor tester: speed/accel, focus stall, homing tabs
    ├── arm_bridge/             <- serial link between ROS and the firmware
    ├── arm_config/             <- the hardware config: arm.yaml and lens.yaml
    ├── arm_description/        <- the v1 arm URDF, kept but not the current arm
    ├── arm_description_v2/     <- the current arm URDF (camera_arm_v2.urdf.xacro)
    ├── arm_teleop/             <- live jogging from a game controller or keyboard pad
    ├── camera_path_editor/     <- the path editor GUI
    ├── camera_path_ik/         <- IK and path playback (ik_node)
    └── camera_path_interfaces/ <- messages, services and the camera_path_topics names
```

---

## 3. Decisions

### Software architecture

| ID | Decision | Status |
|---|---|---|
| D-01 | Custom firmware with a serial protocol (not micro-ROS, not Klipper) | Decided |
| D-02 | Toolchain: Arduino IDE + STM32duino, one sketch file (was PlatformIO) | Decided (revised 2026-11-07) |
| D-03 | Firmware lives in `firmware/` at the repo root, outside `src/` | Decided |
| D-04 | PC side is a Python ROS 2 node, `arm_bridge`, in `src/` | Decided |
| D-05 | Board buffers timed move segments sent ahead by the PC | Decided |
| D-06 | Firmware works in motor steps; `arm_bridge` converts rad/m to steps | Decided |
| D-07 | Line-based text protocol with sequence numbers | Decided |
| D-08 | Host computer: the team's WSL laptop | Decided |
| D-09 | `ik_node` hands the bridge the whole timed path; the bridge streams it | Decided |
| D-39 | One source of truth for hardware config: `arm_config` owns the yaml; the board gets its driver table at connect | Decided |

**D-01: Custom firmware with a serial protocol.**
micro-ROS only changes how the board talks to the PC; step generation, driver setup and
homing are the same work either way. For this board micro-ROS would also need the
STM32CubeMX/Docker build flow and a custom USB transport. A plain serial protocol can be
tested by hand from a serial terminal with no ROS running, which matters most during bring-up.
Klipper was rejected because its motion planner expects printer-style kinematics, not
coordinated moves of our 6 joints.
*Consequence:* keep all communication code in one firmware module (`protocol`) so it could be
swapped for micro-ROS later without touching motion code.

**D-02: Arduino IDE + STM32duino, one sketch file.**
The Arduino framework (STM32duino) is easy to start with, and the `TMCStepper` library
supports both the TMC5160 and TMC2209. The firmware started as a PlatformIO project with PC
unit tests and a simulator, copied into an Arduino sketch for flashing (D-34). On 2026-11-07
that was replaced by a single sketch, `firmware/arm_firmware/arm_firmware.ino` (plus
`build_opt.h` for the 12 MHz crystal), edited and flashed directly in Arduino IDE. On
2026-11-22 a protocol v3 sketch, `firmware/arm_firmware_v3/`, was added beside it: it takes
the driver table from arm.yaml, sent by `arm_bridge`. On 2026-12-11, with v3 running on the
arm, the v2 sketch was removed.
*Consequences:* STM32duino's generic F446ZE board with our own clock setup and pin map. No PC
build of the firmware any more: no C++ unit tests and no `arm:=sim`; the Python fake board
(`arm:=fake`) is the stand-in for the board. Setup details: `firmware/README.md`.

**D-03 / D-04: Repo layout.** colcon only builds folders with a `package.xml`; the firmware
needs a cross-compiler instead, so it lives next to `src/`. `arm_bridge` is Python to match
the existing packages (`pyserial` for the port).

**D-05: Buffered timed segments.**
The PC sends segments like "reach these joint positions in 50 ms" a few hundred ms ahead; the
board queues and plays them back to back.
*Why:* USB passthrough into WSL (usbipd) can pause for tens of ms. Without a buffer the arm
would stutter or jerk on every pause.
*Consequences:*
- Pressing Stop on the PC takes effect after what is already queued unless the firmware
  supports an immediate `STOP` that clears the queue and decelerates (it must, see D-32).
- `camera_path_ik` currently publishes positions at a fixed 20 points/s with no timing.
  It will need to send a duration (or timestamp) with each point.
- Flow control: the board reports how many free queue slots it has (in every reply), and
  `arm_bridge` never sends more than that. Otherwise the PC could overflow the queue.
- If the queue runs empty mid-motion (PC fell behind), the board decelerates to a stop and
  reports it, instead of jumping when the next segment arrives.

**D-06: Steps on the board, units on the PC.**
The firmware only knows steps, step limits and homing settings. `arm_bridge` converts units
with each joint's steps per unit, which `arm_config` computes from microsteps and
transmission in `arm.yaml` (D-39).
*Why:* the motor and transmission numbers change as the hardware is measured (D-14, D-15).
Editing a config file and restarting a node is much faster than re-flashing. (The
board could easily do the math itself; this is about convenience, not processing load.)
*Example:* 200 steps/rev × 16 microsteps × 5:1 gearbox = 16,000 steps per joint turn
= 2,546 steps/rad, so Theta = 0.5 rad is sent as 1,273 steps.
*Consequences:*
- Commands typed by hand into a serial terminal are in steps.
- Soft limits are needed on the board for safety (in steps) and on the PC for IK (in rad/m).
  To keep one source of truth, `arm_bridge` sends the step limits to the board when it
  connects, and the board refuses motion until it has them.
- The board also gets its driver table at connect (D-39), so the firmware holds no
  per-driver settings either.

**D-07: Line-based text protocol with sequence numbers.**
One command per line, plain text (`HOME`, `SEG ...`, `STATUS`, `STOP`, `ENABLE`), so anyone
can drive the board from a serial terminal. Each command carries a sequence number and the
board's reply echoes it, so `arm_bridge` knows which command an `OK` or `ERR` belongs to and
can detect a lost line. Exact commands to be defined in a protocol section.

*Why it's enough:* USB already checks every packet for corruption, and our traffic is tiny
(about 50 segments/s × ~60 bytes = 3 KB/s on a 12 Mbit/s link). Readability matters more
than compactness.

Options considered:

| Option | What it is | Pros | Cons |
|---|---|---|---|
| **Plain text lines** (chosen) | `SEG 12 50 1200 -340 ...\n` | Type and read by hand; any serial terminal works; trivial to parse in Python | Bigger messages; no checksum of its own (USB covers this) |
| Text + checksum | Same, with a checksum at the end of each line (how 3D printer firmware sends G-code) | Catches corruption on noisy links (e.g. raw UART, long cables) | Harder to type by hand; not needed over USB. Easy to add later if needed |
| JSON lines | `{"cmd":"seg","seq":12,"ms":50,"steps":[...]}` | Self-describing, easy to extend, `json` in Python, ArduinoJson on the board | Verbose, needs a JSON library on the board, still awkward to type |
| Binary packets | Packed structs, framed (e.g. COBS) with a CRC | Smallest and fastest, robust framing | Not human-readable; need a tool for every test; struct layouts must match exactly on both sides |
| Schema-based (Protocol Buffers via nanopb, MessagePack, CBOR) | Messages defined in a schema file, code generated for both sides | Versioned, typed, compact | Extra libraries and a code-generation step; overkill for ~6 commands |
| G-code | The 3D printer language (`G1 X10 Y20 F3000`) | Familiar, existing tools | Built for Cartesian moves and feed rates, not timed joint segments; we'd bend it to fit |
| Modbus RTU | Industrial register-based protocol | Standard, many tools | Built for reading/writing registers, poor fit for streaming motion |
| micro-ROS | Board speaks ROS directly | Native ROS topics | Ruled out by D-01 |

If the protocol module is kept separate (D-01), moving to binary or JSON later only changes
that module and the matching code in `arm_bridge`.

**D-08: Host is the WSL laptop.**
*Consequences:* the board's USB serial must be attached to WSL with `usbipd-win` every time
it is plugged in. Add a udev rule so it always appears under a fixed name (e.g. `/dev/octopus`).
A native Linux machine or Raspberry Pi can replace it later without firmware changes.

**D-09: The bridge gets the whole path, then streams it.**
`ik_node` publishes the solved path once, as a standard `trajectory_msgs/JointTrajectory`
(every point with its time), on `/camera_path/trajectory`. `arm_bridge` keeps the latest
one and, when told to run, streams it into the board's queue ahead of time (D-05).
*Why:* if the bridge only saw `ik_node`'s live 20 Hz poses it could never send ahead, and
any USB pause would empty the board's queue.
*Consequences:*
- The speed dropdown scales the whole path's timing (same proportions, faster or slower).
  `ik_node` applies it to the published trajectory; the bridge uses whatever was published
  when Run was pressed. Changing it during a run only affects the next run.
- Play, Pause and the slider stay preview-only. Running the real arm is a separate
  Run on arm / Stop arm control, so scrubbing never moves hardware.
- Before a path, the bridge moves the arm from where it is to the path's first point, timed
  from per-joint speed and acceleration limits in `arm.yaml`.
- With hardware (or the fake board) attached, RViz's main arm shows the board's reported
  position and the preview is drawn as a see-through ghost arm.
- There are no encoders. The "position" the board reports is the steps it has sent, not a
  measurement. Missed steps (stall, collision) are not detected (D-29 deferred).

**D-39: One source of truth for hardware config.**
Built 2026-11-22 (`docs/source_of_truth_plan.md`); proven on the arm with protocol v3 on 2026-12-11.
The `arm_config` package (`src/arm_config/`) owns `config/arm.yaml` and `config/lens.yaml`.
The URDF (`camera_arm_v2.urdf.xacro`, in `arm_description_v2`) takes each joint's type, limits
and velocity from `arm.yaml`. The firmware holds no motor config: only pins, sense resistors
and timing. When it connects, `arm_bridge` sends the driver table (`DRIVER` for each driver,
then `COMMIT`) and `LIMITS` (protocol v3, section 4). The board keeps every driver disabled
and refuses motion until it has the table. After the first `COMMIT` the table is fixed until
the board is reset. Driver slots are in the config too; the firmware keeps only the pin map
for each slot. Topic names are defined once, in the `camera_path_topics` module.
*Consequences:*
- Changing a microstep count, current, slot, gear ratio or limit means editing only
  `arm.yaml`, then restarting `arm_bridge`.
- A change to the driver table (slot, type, current, microsteps, `invert_dir`) also needs a
  board reset. No reflashing.
- `ros2 run arm_config arm_config_show` prints the derived values, so a change can be checked
  before it is run.

### Hardware: drivers, motors, power

| ID | Decision | Status |
|---|---|---|
| D-10 | Driver per joint: TMC5160T Pro on Theta, Z1, Z2, R; TMC2209 on Yaw, Pitch, Focus | Decided |
| D-11 | All drivers plug directly into Octopus driver slots | Decided |
| D-12 | Z axis is driven by 2 motors on 2 separate drivers | Decided |
| D-13 | Power: every driver on 24 V (was 48 V for Theta/Z1/Z2/R) | Decided |
| D-14 | Motor models, currents and step angles | Open (later) |
| D-15 | Transmission per joint (gear ratio / belt / leadscrew) | Partly decided (Yaw, Pitch, Focus) |
| D-16 | Driver slot assignment: Driver1–3 Focus/Pitch/Yaw, Driver4–7 R/Z2/Z1/Theta | Decided |
| D-17 | Z is driven by a belt and pulley system | Decided |
| D-34 | Board: BTT Octopus with the STM32F446ZE; flashed from Arduino IDE with STM32CubeProgrammer | Decided |
| D-35 | Lens focus is a sixth motor axis, set from the camera-to-focus-point distance | Decided |
| D-37 | Microsteps per joint in arm.yaml (1/16; Theta 1/8), interpolation to 1/256 on every driver; SpreadCycle on Theta/Z/R, StealthChop on Yaw/Pitch/Focus | Decided (for now) |

**D-34: STM32F446 board, flashed from Arduino IDE.**
The team switched from the Octopus Pro v1.1 (STM32H723) to an Octopus with the STM32F446ZE
(180 MHz Cortex-M4, 12 MHz crystal). Its pins are the Octopus V1.1 / Pro V1.0 set, confirmed
by the team's driver test sketch that ran on it. The board is flashed from a different computer
with Arduino IDE and STM32CubeProgrammer (USB DFU with the BOOT0 jumper, or SWD).
*Consequences:*
- The firmware is the Arduino sketch `firmware/arm_firmware_v3/` (D-02).
- The firmware starts at 0x08000000: flashing replaces BTT's SD-card bootloader.
- The 50 kHz step interrupt has 3600 CPU cycles per tick at 180 MHz (was 8000 on the H723).
  ⚠ Verify on the board that a full-speed move with all 7 drivers keeps up.
- Motor power is 24 V (D-13), within the plain Octopus V1.1's limit of about 28 V.

**D-10 / D-11: Drivers.**
TMC5160s are configured over SPI, TMC2209s over single-wire UART, both through the Octopus
slot pins.
*Consequences:*
- ⚠ Verify: each Octopus slot has mode jumpers under the driver (SPI vs UART). They must be
  set per slot to match the driver in it.
- 7 drivers used, out of the board's 8 slots: Driver0 is spare.

**D-12: Dual-motor Z.**
Both Z motors get the exact same step commands from the firmware, so they move as one joint.
To ROS it is still a single `Z` joint.
*Consequences:*
- If one motor skips steps, the two sides go out of line. The carriage is stiff enough to
  keep itself aligned, so we use a single Z switch (see D-21).
- Both Z drivers must use the same current and microstep settings.
- See D-13: both are on 24 V.

**D-13: One 24 V supply.**
Every driver runs from 24 V. This replaced the earlier plan of 48 V for Theta/Z1/Z2/R and
24 V for Yaw/Pitch/Focus.
*Consequences:*
- No per-slot voltage to get wrong, but the NEMA 23s (Theta, Z, R) lose torque at a lower
  speed than they would on 48 V: expect lower top speeds before they skip steps.
- Supply sizing: about 0.6 A holding, about 2 A in normal running, up to about 7.5 A for
  fast, loaded moves on every axis. A 24 V, 10 A (240 W) supply has headroom.

> **⚠ Critical:** the TMC2209 is rated for about 29 V maximum, and it shares the rail with
> the NEMA 23s, which push voltage back onto the supply when they slow down. Put a large
> capacitor (≥1000 µF, ≥35 V) across the motor supply, and keep accelerations gentle on a
> bench supply (it can't absorb that energy).

The main 24 V input also powers the board's logic (MCU), so cutting the 24 V supply resets
the board and loses its homed position. Matters for the e-stop (D-30).

**D-14 / D-15: Motors and transmissions.** The motor models, ratings, run and hold currents,
microsteps and transmissions live in `src/arm_config/config/arm.yaml`, with each joint's motor
and rating in its comment. Do not copy them here; change them there.
Run currents are about 70-75% of rated; hold current is half of run.
⚠ Verify: the NEMA 23's 3.0 A is listed by resellers as "peak"; if it is the amplitude rather
than RMS, 2.0 A RMS is near its limit, so watch motor temperature.

Transmission status: Theta is measured; Yaw and Pitch come from the CAD (tooth counts measured
from the exported meshes) and the McMaster part numbers; Focus's lens gear tooth count is
estimated; the Z and R belts are guesses. Their values are marked `GUESS`, `ESTIMATED` or
`MEASURE` in the yaml.
⚠ Verify: the lens gear's tooth count, and how the two Pitch motors are driven (one driver or
two, D-10).

**D-17: Belt-driven Z.**
Belts can be back-driven: the weight of the carriage turns the motors when they aren't
holding. So Z **will fall** whenever the Z motors lose power or are disabled. See D-31.

**D-35: Lens focus axis.**
The camera has a manual cine prime: a 7Artisans "Dream" T1.5 (the CAD shows the 35 mm; the
35/50/75 mm all have a 300° focus throw with hard stops and 0.8 module gears). A NEMA 14 on
the follow-focus mount turns the focus ring through a gear. There is no zoom.
*Consequences:*
- Focus is joint 6, `FOCUS`, on Driver1 (TMC2209, 24 V). Protocol v3 (section 4) carries it in
  every position list (FOCUS was added in v2).
- The PC owns the lens model, like every other unit conversion (D-06):
  `src/arm_config/config/lens.yaml` turns camera-to-focus-point distance into a ring angle
  (rad, 0 at the infinity stop). It starts as an ideal model (angle ∝ 1/distance) and is
  replaced by measured points once the real lens is calibrated; nothing else changes.
  `src/arm_config/config/arm.yaml` turns ring angle into motor steps (gear ratio).
- camera_path_ik sends focus as a joint named `Focus` alongside the URDF joints; it is not in
  the URDF.
- Points closer than the lens's minimum focus distance are clamped to the close stop and
  logged.
- ⚠ Verify: focal length (printed on the barrel), lens gear and pinion tooth counts, and the
  sensor plane's offset from the URDF camera frame.
- At T1.5 depth of field is a few cm at 1 m, so the arm model's camera position must be
  accurate at close range.

**D-37: Microstepping and chopper modes.**
Priorities: speed and torque first, then smoothness and noise (vibration shows in the footage).
- **1/16 microsteps on most joints; Theta is 1/8.** Microsteps are set per joint in
  `src/arm_config/config/arm.yaml` (`microsteps:`), and every driver on a joint uses that value.
  At 1/16 the firmware sends at most 40000 steps/s per joint (50 kHz tick), which is 750 RPM,
  about as fast as a stepper keeps useful torque. Finer settings would make the firmware the
  speed limit (1/32: 375 RPM). Microstepping level barely changes torque at speed. Theta's
  18:1 gear already gives fine steps, and 1/8 doubles its speed cap (2026-11-14).
- **Interpolation on** (`intpol`, set in the firmware for every driver): each driver smooths
  every microstep into 1/256 steps using the timing of the previous step. 1/256 smoothness at
  1/16 step rates. It doesn't change the coil current, so torque is unchanged; the motor lags
  its step input by at most one 1/16 step.
- **SpreadCycle on Theta, Z, R** (TMC5160): full torque at all speeds and the best response
  to load changes; Z holds the arm against gravity. Hiss when stopped is electrical noise,
  not vibration. The firmware sets this for every TMC5160 (`configure5160()`), not per joint.
- **StealthChop on Yaw, Pitch, Focus** (TMC2209): nearly silent and very smooth when slow,
  which is what the camera sees. It loses torque under hard acceleration and at high speed,
  and tunes itself on its first moves (`pwm_autoscale`), so make the first moves after power-up
  gentle. Focus homing by stall (D-36) needs StealthChop.
- Later, if Yaw/Pitch skip steps on fast moves: hybrid mode (StealthChop below a speed,
  SpreadCycle above, `TPWMTHRS`), with the switch-over set from a bench skip test.
- These match each chip's power-up default, so nothing changes from earlier firmware except
  interpolation, which is now set explicitly.

**D-16: Slot assignment.** Set in `src/arm_config/config/arm.yaml` (each joint's `drivers:`),
which `arm_bridge` sends to the board when it connects (protocol v3); pins are in Section 2
of `firmware/arm_firmware_v3/arm_firmware_v3.ino`. Each switch is on the STOP_n that matches
its joint's slot.

| Slot | Joint | Driver | Supply | Mode jumper | Homing input |
|---|---|---|---|---|---|
| Driver0 | spare | | | | STOP_0 (PG6) spare (e-stop later) |
| Driver1 | Focus | TMC2209 | 24 V | UART | STOP_1 (PG9) = this driver's DIAG (stall), jumper **fitted** (D-36) |
| Driver2 | Pitch | TMC2209 | 24 V | UART | STOP_2 (PG10) |
| Driver3 | Yaw | TMC2209 | 24 V | UART | STOP_3 (PG11) |
| Driver4 | R | TMC5160T Pro | 24 V | SPI | STOP_4 (PG12) |
| Driver5 | Z2 | TMC5160T Pro | 24 V | SPI | none (follows Z1; STOP_5 spare) |
| Driver6 | Z1 | TMC5160T Pro | 24 V | SPI | STOP_6 (PG14), the one Z switch |
| Driver7 | Theta | TMC5160T Pro | 24 V | SPI | STOP_7 (PG15) |

The TMC2209s are grouped on Driver1–3 and the TMC5160s on Driver4–7, so the mode jumpers are
easy to check at a glance. The firmware reads each joint's endstop from its first driver's
slot (`jointEndstop()`), so moving a joint to another slot moves its endstop too. Driver7's DIR pin is PA14, the SWD clock: with THETA
there, flash over SWD with "connect under reset" (or use USB DFU).

> Use the **Octopus V1.1 / Pro V1.0 (F446)** pin map (D-34), not the Pro v1.1 (H723) one:
> e.g. Driver3's enable pin is PA0 here, and PA2 (the Pro v1.1's Driver3 enable) is the HE0
> heater output. The firmware drives all heater and fan outputs off at boot as a precaution,
> then switches FAN0 (PA8, connector J50) and FAN1 (PE5, connector J51) on: the electronics'
> cooling fans, always on.

### Homing and position

| ID | Decision | Status |
|---|---|---|
| D-20 | Every axis homes to a physical switch (no sensorless homing) | Superseded for Z and R by D-38; holds for Theta, Yaw, Pitch (D-40) |
| D-21 | Z has a single homing switch | Superseded by D-38 (Z homes by stall) |
| D-22 | Homing order: R, Z, Theta, Yaw, Pitch | Superseded by D-26 |
| D-23 | Switches are optical endstops (slotted optical gates) | Decided; Theta, Yaw, Pitch only (D-40) |
| D-24 | Optical endstop wiring and polarity | Wiring decided (D-40); polarity set in arm.yaml (`gate_blocked_reads`), to check with `ENDSTOPS` |
| D-25 | Homing direction: Z homes up, R homes outward; Theta/Yaw/Pitch defined later | Superseded for Z and R by D-38 (Z up, R **in**); Theta/Yaw/Pitch decided in D-40 |
| D-26 | Homing order: Pitch, Yaw, Theta, Z, R | Decided |
| D-27 | Startup procedure: arm placed in its rest position before homing | Decided |
| D-28 | Long "half-vane" flags so each sensor tells which side of home it's on | Superseded by D-40 (small tabs) |
| D-29 | StallGuard as a backup stop during homing | Deferred (later quality-of-life feature) |
| D-36 | Focus homes by stall detection into the lens's infinity stop (exception to D-20) | Built with D-38's sequence (2026-12-08), untested on the lens |
| D-38 | Z and R home by StallGuard2 into hard stops: Z up to its top stop, R in to fully retracted; one joint at a time, chosen by hand; stall = a drop from the learned free-running reading; fast search then slow touches | Decided (2026-12-08); built, untested on the arm |
| D-40 | Theta, Yaw and Pitch home to optical gates with small tabs: Theta and Yaw clockwise seen from the top, Pitch camera down; one joint at a time; one polarity setting for every gate | Decided (2026-12-12); built; Yaw's gate works on the arm (2026-12-14) |
| D-41 | Pitch homes by StallGuard4 into a hard stop instead of its gate (it can't turn all the way round) | Rejected (2026-12-14): StallGuard did not work for Pitch on the arm. Reopened (2026-12-14): Pitch now tilts CAMERA BACK (camera up, direction +1; flipped from forward the same day) into its stop by stall, then 3 touches; DIAG jumper on Driver2, gate unplugged. Untested on the arm; the gate block is kept commented in arm.yaml to switch back |

**D-20: Switches on every axis.**
*Status (2026-12-12):* Z and R home by stall instead (D-38), Focus too (D-36); Theta, Yaw
and Pitch home to optical gates (D-40).
Replaces the earlier idea of using StallGuard (sensorless) on Yaw/Pitch.
*Consequences:*
- ⚠ Verify: on the Octopus, "DIAG" jumpers connect each driver's stall output to the matching
  endstop pin. With physical switches on those pins, the DIAG jumpers must be **removed**.
- StallGuard is not used in the first firmware. It may be added later as a homing backup
  (D-29, deferred) or for collision detection.
- Endstop inputs needed: Theta, Z, R, Yaw, Pitch = 5 (6 with an e-stop input), out of
  8 on the board.

**D-21: One Z switch.**
The Z carriage is stiff enough to keep its two sides aligned, so both Z motors home together
to one switch. If the carriage is ever found twisted, revisit with a second switch so each
side can home separately.

**D-22: Homing order: R, Z, Theta, Yaw, Pitch. Superseded by D-26.**
Assumed homing pulled the arm in and down. Replaced once we decided the arm starts in its
rest position (D-27) and homes outward from it.

**D-23: Optical endstops.**
*Status (2026-12-12):* used on Theta, Yaw and Pitch (D-40): HESAI A110 modules (the
RAMPS-style slotted gate, ~3 mm slot, 5 V). Each trip is caught by the step interrupt and
the joint slows down past it, which a small tab allows.
A slotted optical gate: an infrared beam across a slot, broken by a flag (a thin tab) fixed
to the moving part. No contact, so no wear, and the trigger point repeats well.
*Consequences:*
- An optical gate detects **one position**, it is not a physical stop. The flag can pass
  through it, so the firmware must stop as soon as the beam breaks. The ends of travel away
  from the switch are protected only by the firmware's soft limits (D-32).
- Sensitive to dust in the slot and to strong sunlight/IR. Keep slots clean and shaded.
- Precise homing: approach fast until the beam breaks, back off, then approach slowly and
  take the slow trigger point as zero.
- Theta: if it can rotate far enough for the flag to reach the gate from both sides,
  homing must always approach from the same side (D-25).

**D-24: Optical endstop wiring and polarity.**
*Status (2026-12-12):* the Octopus DIAG0–7 connectors are 3-pin (5 V, GND, signal; PG6, PG9,
PG10–PG15), the pins are 5 V tolerant, and the firmware pulls them up (so an unplugged gate
reads 1). Wiring: D-40. The blocked level is not known yet, so it is a setting:
`gate_blocked_reads` in arm.yaml, one value for every gate (they are the same part), sent at
connect. Gates are read only while homing: a tab passing a gate during a path is not a fault
(the joints are continuous for now), so the last bullet below is not built.
Optical endstop modules have 3 wires (power, ground, signal), unlike 2-wire mechanical switches.
- ⚠ Verify: the voltage on the Octopus endstop connector's power pin (3.3 V or 5 V), that
  our modules work at that voltage, and that their signal won't exceed what the STM32 input
  accepts.
- Proposed polarity: "beam blocked" reads as triggered, with the input pulled up so that a
  **disconnected signal wire also reads as triggered**. A broken wire then stops the axis
  instead of letting it run past the switch. ⚠ Verify with our modules: which level they
  output when blocked.
- Firmware treats "triggered" outside of homing as a fault and stops.

**D-25: Homing direction per joint (partly decided).**
*Status (2026-12-12):* Z and R: D-38. Theta and Yaw home clockwise seen from the top, Pitch
camera down (D-40); with one small tab, Theta always approaches its gate from the same side.
- **Z homes up.** Z rests at its bottom-out (lowest) position. Its gate is a short distance
  above that, so homing moves Z up until the beam breaks.
- **R homes outward.** R rests fully retracted; its gate is a short distance out, so homing
  extends R until the beam breaks.
- **Theta, Yaw, Pitch:** open. Which way does each move to find its gate, and can Theta reach
  its gate from both sides?

*Consequence:* Z and R home *away* from their hard stops, toward a gate. If the arm starts on
the far side of the gate (e.g. Z left partway up), moving "up to find the gate" would never
find it and would run on toward the other end. Handled by D-27 and D-28.

**D-26: Homing order: Pitch, Yaw, Theta, Z, R.**
The arm starts in its rest position (D-27), so homing works outward from the wrist:
1. Pitch.
2. Yaw.
3. Theta.
4. Z (moves up to its gate).
5. R (extends to its gate).

Each joint finishes homing before the next starts.

**D-27: Startup procedure.**
Before power-on/homing, the team places the arm in its rest position by hand: Z bottomed out,
R fully retracted, the wrist near zero. This is stable (Z sits on its bottom stop, so it
can't fall) and puts every joint a short, known distance from its gate.
*Firmware consequences:*
- Each joint's homing search distance is limited to a little more than the rest-to-gate
  distance. If the beam hasn't broken by then, homing stops with an error instead of
  driving to the far end.
- If a sensor already reads blocked when homing starts, the joint first moves back off it
  (only possible to do safely with D-28), then homes normally.

**D-28: Half-vane flags (proposed, for the mechanical team).**
Make each flag long enough to block the beam over *all* of the travel on one side of home
(a "half-vane"), instead of a thin tab. The sensor then reads blocked on one side of home and
clear on the other. At startup the firmware knows which way to move, even if the arm wasn't
put in its rest position, and Theta can't approach from the wrong side.
If not possible on some joint, that joint relies on D-27 alone.

```
Thin tab (usual):        clear  clear  clear [BLOCKED] clear  clear  clear
                         -> when "clear", you can't tell which side of home you're on

Half-vane:               BLOCKED BLOCKED BLOCKED | clear  clear  clear
                                                 ^ home = the edge
                         -> blocked: move one way; clear: move the other way
```
For a linear joint (Z, R) the vane is a long strip on the moving part that ends at home. For
a rotating joint (Theta, Yaw, Pitch) it's an arc, or a half-disc if the joint can turn a
full circle. The firmware always finishes its approach to the edge from the same side, so
zero is repeatable.

**D-29: StallGuard as a homing backup (deferred).**
Not in the first firmware: the startup procedure (D-27) and the short search distance make
it very unlikely to be needed. Notes kept for when it's added later.

While a joint searches for its gate, the firmware also watches the driver's StallGuard
reading. If the motor stalls against something (a hard stop, or an obstacle), homing stops
with an error. Together with the short search distance (D-27), this catches the "arm wasn't
in its rest position" case: e.g. Z started above its gate and runs up into its top stop.

The optical gate stays the only source of the zero position. StallGuard only stops the
search; it never sets zero.

*Consequences and limits:*
- StallGuard only works within a speed range: it's unreliable at very low speeds. The fast
  first pass of homing is protected; the slow second approach (only a few mm or degrees from
  the gate) relies on the search distance alone.
- It needs tuning per joint (a sensitivity threshold), and the result changes with speed,
  supply voltage and load. Z is loaded by gravity while moving up, so it will tune
  differently from the others. Tuning happens once motors and mechanics are final.
- The motor still bumps the stop before the stall is detected. Keep homing speed and current
  low enough that this is harmless.
- TMC5160 (Theta, Z1, Z2, R): StallGuard2, works in SpreadCycle mode. Firmware reads it over
  SPI (fast). Both Z drivers are checked; a stall on either stops Z.
- TMC2209 (Yaw, Pitch): StallGuard4, only works in StealthChop mode. Read over the UART
  link, which is slower. ⚠ Verify the polling rate is fast enough at homing speed.
- The drivers' DIAG (stall) pins can't be used: their jumpers are removed because the
  optical endstops occupy those endstop pins (D-20). So the firmware polls the registers
  instead of getting an interrupt.

**D-36: Focus homes sensorlessly (built 2026-12-08, with D-38's sequence).**
The lens has solid hard stops at both ends of its focus throw, and there's no room for an
optical gate on the ring. Focus homes by driving toward infinity at low current until the
TMC2209's StallGuard4 trips; that stop is ring angle 0.
*Consequences:*
- Exception to D-20 (switches on every axis), for this axis only.
- Driver1's DIAG jumper stays **fitted** so the stall output reaches STOP_1 as an input
  (D-29's polling concern doesn't apply). The TMC2209 is already in StealthChop, which
  StallGuard4 needs.
- Needs tuning on the real lens (`SGTHRS`, `TCOOLTHRS`, homing speed and current); ignore the
  first steps while accelerating. Approach targets from the same side to take up gear backlash.
- 2026-11-13, first step: a **stall test** before any homing. The ring is put on one hard
  stop by hand (zero, the close-focus end for this test), and the bench-build firmware's
  `STALLSEEK` turns it until StallGuard trips at the other stop. arm_bench's motor_test
  window ("Focus stall test" tab) compares the measured steps with arm.yaml's prediction
  (300° × steps_per_unit = 4800), shows the implied lens tooth count, and graphs
  StallGuard live so the threshold can be picked. Bench and run builds are one sketch with a
  `BENCH_TESTS` switch.
- 2026-12-08, homing built: Focus uses D-38's sequence and detector (arm.yaml `homing:` for
  FOCUS, `HOME FOCUS`). The TMC2209's SG_RESULT is read over its UART (about 6 ms a read, so
  at most every 10 ms) for the drop; its DIAG pin (STOP_1, jumper fitted), set by `SGTHRS` =
  the `sgt` key, is the backstop and is checked from the step interrupt. A DIAG already high
  before the move is `HOME_FAILED reason=diag_high` (jumper missing or SGTHRS too high). The
  stop is infinity, ring angle 0.

**D-38: Z and R home by StallGuard into hard stops (2026-12-08).**
No optical gates on Z and R: each homes by driving into a hard stop until the TMC5160's
StallGuard2 says the motor stalled. The stop is the joint's position (`stop_at` in arm.yaml).
- **Z homes up** into its top stop (as D-25, but to a stop, not a gate). **R homes in** to
  fully retracted (the opposite of D-25's "outward"); fully retracted is R = 0.
- **One joint at a time, chosen by hand** (the editor's Home ▾ menu, `HOME <joint>`), while
  Theta, Yaw and Pitch have no homing yet. The arm counts as homed once every joint's
  position is known, from homing or from "Set home here" (`SETPOS`); "Set home here" keeps
  the joints that were homed where homing put them.
- The settings live in arm.yaml's `homing:` block per joint; arm_bridge sends them at
  connect, in steps, as `HOMECFG` (the moves) and `HOMESG` (the detector).
- **Detection is relative** (decided 2026-12-08, replacing a fixed `sgt` trip): each approach
  first *learns* the free-running reading (mean and noise over `learn` readings, once the
  joint is at speed and has run 60 ms), then calls a stall when the average of `filter`
  readings falls below baseline − max(`drop` × baseline, 4 σ) for `confirm` averages in a row.
  The baseline follows slow drift while not dropping. This absorbs what a fixed threshold
  can't: Z's gravity load going up, temperature, current. `sgt` only places the free-running
  reading mid-range (TMC5160: aim for 300..500; arm_bench's Auto sgt finds it). Backstops: a
  0 reading or the TMC5160 stall flag; on a TMC2209, its DIAG pin.
- **Sequence:** optional clearance away from the stop (the joint may start against it) → a
  **fast search** toward the stop at `fast_speed`, at most `search` (finds the end) →
  `touches` (3) × (retreat `retouch`, then approach at `speed`, about 1 motor rev/s) →
  position = `stop_at` at the **median** touch → if the touches spread more than
  `max_spread`, `HOME_FAILED reason=spread` → back off `backoff`. arm_config refuses a
  `retouch`/`clearance` shorter than the *blind distance* an approach needs before it can see
  a stall (ramp + 60 ms settle + learn + filter + confirm readings).
- The firmware steps every homing move from the step interrupt. TMC5160 joints read
  `DRV_STATUS` over SPI once per full step; both Z drivers are tracked separately and either
  stalling stops Z. No DIAG jumpers on Z/R: STOP_n is not used for them.
- `HOME <joint> TRACE` streams every reading (`! SG`) and each stopping point (`! TOUCH`), and
  the bench build's `SGSCAN` streams readings over a plain move: arm_bench's Homing tab plots
  both and suggests arm.yaml values (copied in by hand, so arm.yaml keeps its comments).
*Consequences and limits:*
- SpreadCycle is already on for Theta/Z/R (D-37), which StallGuard2 needs. It works only
  above some speed (about 1 motor rev/s); the homing speed is set for that (0.04 m/s with the
  40 mm/rev belt pulley).
- A trip while moving freely would take a wrong position *silently*; the touches guard
  against it (an early trip on one touch shows as spread), and HOMED reports the baseline,
  noise, touch offsets and how many stops the backstop caught rather than the drop (a sign
  the drop is set too deep). Too shallow a drop grinds into the stop until the backstop or
  the search runs out.
- Repeatability is about what StallGuard gives (roughly a full step or two), coarser than an
  optical gate; the median of 3 slow touches tightens it. Fine for Z, R and Focus.
- Z's belts aren't tight: homing up into the top stop keeps the slack on the other side.
  (A down-then-up belt-tension sweep was discussed; not built. The Homing tab's scans can
  show it.)
- D-27's rest position still holds; R's clearance move goes outward, so R must not start
  against its outer stop.

**D-40: Theta, Yaw and Pitch home to optical gates (2026-12-12).**
Each has a slotted optical gate (D-23) and a **small tab** on the moving part (not D-28's
half-vanes). Homing finds where the gate trips; that is the joint's `gate_at`.
- **Directions:** Theta and Yaw home **clockwise seen from the top**, Pitch **camera down**.
  Both are `direction: -1` (the URDF axes: Theta and Yaw +z, so + is counterclockwise;
  Pitch + tilts the camera up).
- **One joint at a time** from the editor's Home ▾ menu (`HOME <joint>`), like D-38. No
  "Home all".
- **Wiring:** each gate on its joint's first slot's DIAG connector, matching 5 V / GND /
  signal: Theta → DIAG7 (PG15), Yaw → DIAG3 (PG11), Pitch → DIAG2 (PG10). Remove the DIAG
  jumpers under Driver7, Driver3 and Driver2 (with one fitted, the driver's DIAG output
  fights the gate). Focus keeps its jumper on Driver1 (D-36); Z and R use none.
- **Polarity:** one top-level arm.yaml setting, `gate_blocked_reads: 1|0`, for every gate:
  what `ENDSTOPS` shows with a slot blocked. Changing it needs only an arm_bridge restart.
- **Sequence** (arm.yaml `homing:` with `method: gate`): if the gate starts blocked, move
  off the tab (`-direction`, at most `flag_width`) → a fast search toward the gate at
  `fast_speed`, at most `search` (a little over a turn; Pitch its travel) → `touches` (3) ×
  (back off past the trip by `retouch`, approach at `speed`) → position = `gate_at` at the
  **median** trip; touches spread more than `max_spread` = `HOME_FAILED reason=spread` →
  move to `gate_at − direction × backoff`, clear of the gate. Each trip is noted by the step
  interrupt at the step it happens, then the joint slows to a stop past it.
- **Protocol:** `HOMECFG` (as D-38; `stop_pos` = `gate_at`, `clearance` = `flag_width`) then
  `HOMEGATE <joint> <blocked 0|1> <touches> <max_spread>` instead of `HOMESG`. `HELLO`
  reports `homing=stall,gate`; arm_bridge doesn't offer gate homing on older firmware.
  Failures: `no_gate` (never tripped), `gate_stuck` (never cleared: the wrong
  `gate_blocked_reads`, an unplugged gate, or `flag_width` too small), `gate_wide` (the
  polarity check: after the first trip the board moves on away from the gate by 2 ×
  `flag_width`, which must read clear; "blocked" that wide means the wrong polarity and a
  trip on the tab's far edge), `spread`.
- **Gate positions** come from arm_bench's calibration (Speed / accel tab, Calibrate box,
  built 2026-12-12, untested on the arm): it measures `gate_at` and `steps_per_unit` and
  shows them as YAML to paste into arm.yaml (it never writes arm.yaml). Until then
  `gate_at` is 0.
*Consequences and limits:*
- Homing runs at the normal current with any driver: no StallGuard settings.
- A wrong `gate_blocked_reads` fails as `gate_stuck` when the joint starts off the tab,
  and as `gate_wide` when it starts on it (2026-12-12: the polarity check). Still check the
  polarity with `ENDSTOPS` before the first homing.
- The polarity check moves away from the gate by 2 × `flag_width` (0.6 rad with the
  starting 0.3): Pitch needs that much room above its gate.
- With one small tab, a joint that starts just past its gate (in the homing direction) turns
  almost a full turn to find it. Pitch can't turn a full turn: it must start above its gate
  (D-27's rest position). Cable wrap is not considered yet.
- Gates are not watched outside homing (D-24).

### Safety

| ID | Decision | Status |
|---|---|---|
| D-30 | Physical e-stop button | Deferred (revisit before running at full power) |
| D-31 | Z must hold position at all times, including power loss | Decided (requirement); method owned by mechanical team |
| D-32 | Software stop layers: GUI stop, firmware `STOP`, watchdog | Proposed |
| D-33 | Board refuses moves until homed, and after any e-stop or fault | Proposed |

**D-30: Physical e-stop (deferred).**
Not designed yet; the team agrees it's worth considering. Leave a spare endstop input free
for it. The case for it:
A software stop and a power switch are not enough on their own:
- The software stop only works if the PC, WSL, USB link and firmware are all working. The
  cases where you need a stop most (frozen program, USB dropped, firmware bug) are the cases
  where it fails.
- A power switch is not designed or placed to be hit quickly; a mushroom e-stop button is.
- NEMA 23 motors with leadscrews and a lifting Z can pinch and crush.

Proposed design, details to decide:
- A latching red mushroom e-stop that cuts **motor power** (24 V to the motors),
  through a relay or contactor rated for DC if switching on the DC side.
- A second contact on the button wired to an Octopus input, so the firmware knows the
  e-stop was pressed, stops sending steps, and requires re-homing.
- Open problem: since main 24 V also powers the board logic (D-13), cutting it resets the
  board. Options: power the board logic from USB or a separate small supply, or accept a
  reset on e-stop (re-home anyway).
- Interacts with D-31: an e-stop removes motor power, so Z must not fall when it does.

**D-31: Z holds position (requirement).**
**Owner: mechanical team.** Firmware needs to know the outcome (e.g. a brake output to control).

A stepper only holds while energized, and Z is belt-driven (D-17), so belts can't hold it.
When the drivers are disabled, power fails, or an e-stop cuts power, **Z will fall** unless
something else holds it. Options:
- **Power-off brake** on the Z motors (or the pulley shaft): spring-applied, released by
  power. Holds whenever power is lost. Firmware releases it before moving. Most reliable;
  costs a part and a driver output.
- **Self-locking worm gearbox** between motor and pulley: can't be back-driven. Slower Z
  and a mechanical change.
- **Counterbalance** (counterweight, gas spring, constant-force spring): makes Z close to
  weightless so it drifts instead of drops. Doesn't guarantee hold, but helps the motors.
- **Rely on motor holding torque only:** holds only while powered. Acceptable for early
  bench testing with the carriage supported, not for the final arm.

*Firmware consequences either way:* never disable the Z drivers on idle; keep a hold current
on Z; apply the brake (if any) before disabling.

**D-32: Software stop layers (proposed).**
1. Stop button in the editor panel → `arm_bridge` sends `STOP`.
2. Firmware `STOP`: clear the segment queue and decelerate all axes to a stop.
3. Watchdog: if the board is moving and hears nothing from the PC for a set time
   (e.g. 250 ms, TBD), it decelerates to a stop.
4. Soft limits on the board: any segment outside the joint limits is rejected.

These are in addition to the physical e-stop, not a replacement.

**D-33: Homing required (proposed).**
After power-on, e-stop, or a limit/fault, the board rejects motion commands until `HOME`
completes.

---

## 4. Serial protocol (v3)

The commands between `arm_bridge` and the board (D-07). This is protocol v3 (`proto=3` in
`HELLO`), the sketch `firmware/arm_firmware_v3/`. The board holds no driver table until the PC
sends one (`DRIVER`, `COMMIT`; D-39). `arm_bridge/protocol.py` and the firmware must both
follow this section; the fake board (`arm_bridge/fake_board.py`) implements it in Python so
the bridge can be tested without hardware.

### Framing

- ASCII text, one message per line, ending in `\n` (`\r\n` also accepted). A request is at
  most 120 characters (the board answers a longer one with `BAD_ARGS`); replies and events
  can be longer. Fields are separated by single spaces.
- **Request:** `<seq> <COMMAND> [args...]`. `seq` is a positive integer the PC increases by
  one per request. When typing by hand, `seq` can be left out; the reply then uses `-`.
- **Reply:** exactly one per request, echoing its `seq`:
  - `<seq> OK q=<free> [key=value...]`
  - `<seq> ERR <CODE> q=<free> [message]`

  `q` is the number of free segment slots in the queue, in every reply (D-05 flow control).
- **Event:** a line the board sends on its own: `! <EVENT> [key=value...]`. Events can
  arrive between any two replies.
- The bridge sends one request and waits for its reply before the next (stop-and-wait).
  At ~100 requests/s over USB that is plenty, and it keeps the code simple.

### Positions and segments

- Positions are absolute **steps** from home, as signed 32-bit integers, in joint order
  `THETA Z R YAW PITCH FOCUS`. Z is one value; the board steps both Z motors (D-12). v2
  added `FOCUS` (D-35) and v3 the driver table (D-39); v1 had the first five joints.
- A segment is `SEG <dur_us> <theta> <z> <r> <yaw> <pitch> <focus>`: move every joint in a straight
  line (constant speed) from where the previous segment ended to these targets, over
  `dur_us` microseconds. The bridge sends the path's points (one every 20 ms) as segments.
- The board checks every segment when it arrives, against the previous segment's end:
  `1000 ≤ dur_us ≤ 1000000`, every target inside the joint's limits, and no joint faster
  than its `max_rate`. It does **not** check acceleration; the PC plans that.
- Segments only start moving after `GO`. Segments sent while running are appended.
- `END` marks the last segment of a run. When the queue empties after `END` the board
  reports `! DONE`. If it empties without `END`, the PC fell behind: the board ramps every
  joint down to a stop and reports `! UNDERRUN` (D-05).

### States

| State | Meaning |
|---|---|
| `IDLE` | Not moving. Accepts everything. |
| `RUNNING` | Playing queued segments. Accepts `SEG`, `END`, `STOP`, `STATUS`, `PING`. |
| `STOPPING` | Ramping down after `STOP`, an underrun or the watchdog. Then `IDLE`. |
| `HOMING` | Homing one joint (`HOME`, D-38). Accepts `STOP`, `STATUS`, `PING`. |
| `FAULT` | Something went wrong that needs `CLEAR`. Clears `homed`. |

Flags reported alongside: `configured` (a driver table committed, `COMMIT`), `limits` (limits
received since `HELLO`), `homed`, `enabled`. Motion (`SEG`, `GO`) needs the last three.
`homed` = every joint's position is known: from `HOME` (that joint) or `SETPOS` (all of
them). `DISABLE`, `FAULT` and the bring-up moves (`SPIN`) forget them all.

### Commands

| Command | Does | OK reply adds |
|---|---|---|
| `HELLO` | Start of a session: stops any motion, clears the queue, the limits, `HOMECFG`/`HOMESG`/`HOMEGATE` and any uncommitted `DRIVER` rows. A committed driver table stays (until reset). Sent on connect. | `proto=3 fw=<version> queue=64 max_rate=40000 max_spin_rate=20000 watchdog_ms=250 min_seg_us=1000 max_seg_us=1000000 min_stall_ma=50 configured=0\|1 homing=stall,gate joints=THETA,Z,R,YAW,PITCH,FOCUS` (the board's caps, read by the PC instead of a copy in its own config; `fw` is the sketch's version; `homing=`: the methods `HOME` offers, `stall` HOMECFG/HOMESG (D-38) and `gate` HOMECFG/HOMEGATE (D-40); 0.8 and older report `homing=stall`) |
| `DRIVER <name> <joint> <slot> <5160\|2209> <invert 0\|1> <current_ma> <microsteps>` | Adds one driver to the pending table (up to 8 rows, after `HELLO`; D-39). `name`: 1..7 letters or digits, unique. `joint`: one of the six. `slot`: 0..7 (the Octopus driver slot). `current_ma`: 50..2400 for a TMC5160, 50..1750 for a TMC2209 (run current). `microsteps`: a power of two, 1..256. Each row is checked alone; the table as a whole is checked at `COMMIT`. IDLE or FAULT only. | |
| `COMMIT <count>` | Checks the pending table and applies it. `count` must equal the number of `DRIVER` rows; no slot or name twice; every joint has a driver; drivers on one joint share `current_ma` and `microsteps`. Applying it sets up the driver pins and objects. Every driver stays off until `COMMIT`. After the first `COMMIT` the table is fixed until reset: an identical table commits OK again (a reconnect), a different one gets `BAD_STATE`. A `COMMIT` with a count or check error clears the pending rows: send them all again. IDLE or FAULT only. | `drivers=<n>` |
| `LIMITS <joint> <min> <max> <max_rate>` | Soft limits in steps and top speed in steps/s for one joint (D-06). Needed for all 6 joints before motion. `max_rate` can't exceed the board's `max_rate`. | |
| `ENABLE` / `DISABLE` | All drivers on / off. `DISABLE` clears `homed` (motors can move unpowered; Z falls, D-31). | |
| `HOMECFG <joint> <dir> <rate> <fast_rate> <accel> <search> <stop_pos> <backoff> <clearance> <retouch>` | A joint's homing moves (D-38), in steps: `dir` ±1 toward the stop, `rate` the touches' and `fast_rate` the search's steps/s (≤ `max_spin_rate`), `accel` steps/s², `search` steps at most, `stop_pos` the position at the stop, `backoff`/`clearance`/`retouch` steps. For a gate (D-40) `stop_pos` is where the gate trips and `clearance` the most the tab can block it. Forgotten at `HELLO`, like `LIMITS`. v3 boards that report `homing=` in `HELLO`. | |
| `HOMESG <joint> <sgt> <current_ma> <drop_pct> <filter> <confirm> <learn> <touches> <max_spread>` | Its stall detector (D-38): `sgt` TMC5160 SGT −64..63 or TMC2209 SGTHRS 0..255 (the DIAG backstop), `current_ma` while homing (up to the run current), `drop_pct` 0..90 (0 = backstop only), `filter` 1..8 readings averaged, `confirm` 1..8 averages below, `learn` 1..64 readings for the baseline, `touches` 0..5, `max_spread` steps (0 = no check). The joint's drivers must be all TMC5160 or one TMC2209. Makes the joint stall-home. Forgotten at `HELLO`. | |
| `HOMEGATE <joint> <blocked 0\|1> <touches> <max_spread>` | Makes the joint home to the optical gate on its STOP pin instead (D-40): `blocked` is the pin's level with the tab in the gate (arm.yaml `gate_blocked_reads`), `touches` 0..5, `max_spread` steps. Any driver. A later `HOMESG` switches back. Forgotten at `HELLO`. Boards that report `gate` in `homing=`. | |
| `HOME <joint> [TRACE]` | Homes one joint (D-38, or D-40 to a gate). IDLE, motors on, `LIMITS`, its `HOMECFG` and `HOMESG` or `HOMEGATE` sent (`touches` > 0 needs `retouch` > 0). Replies at once; finishes with `! HOMED`, `! STOPPED` (after `STOP`) or `! FAULT code=HOME_FAILED`. `TRACE` adds `! SG` per reading and `! TOUCH` per stop. The other joints keep their positions. No watchdog while homing: every move of it ends by itself. | |
| `SETPOS <theta> <z> <r> <yaw> <pitch> <focus>` | Declares the current position of every joint and sets `homed` ("Set home here", for the joints with no homing). A joint `HOME` found stays found only if its value is unchanged. IDLE only. | |
| `SEG <dur_us> <6 targets>` | Queue one segment. | |
| `GO` | Start playing the queue. | |
| `END` | No more segments in this run. | |
| `STOP` | Clear the queue and ramp down to a stop; `! STOPPED` when still. Never refused. | |
| `STATUS` | Report the state. | `state=<S> configured=0/1 homed=0/1 enabled=0/1 limits=0/1 pos=<6 comma-separated> seg=<seq of the segment playing, or 0> found=<6 x 0/1: position from HOME>` |
| `CLEAR` | `FAULT` → `IDLE`. | |
| `PING` | Nothing (keeps the watchdog fed). | |

Bring-up commands (`HELP`, `INFO`, `DRIVERS`, `ENDSTOPS`, `SPIN`) stay for hand testing in
`IDLE`. `HELP` lists them on the board. `DRIVERS` (write each driver's current and microsteps,
check it answers) is the one `arm_bridge` sends, before every `ENABLE`; the fake board answers
it `BAD_CMD`, which the bridge accepts. `ENDSTOPS` prints each joint's endstop input once a
table is committed, else `STOP_0..STOP_7`. The bench build (`BENCH_TESTS 1`) adds `STALLSEEK` for
arm_bench's focus stall test (D-36), and `SGSCAN <joint> <steps> <rate> <accel> <current_ma>
<sgt> <stop 0|1>` for its Homing tab: a plain move streaming `! SG` (with `stop 1` it stops at
the backstop), ending with `! SCANNED joint= pos= moved= hard=0/1`; the joint is no longer
found if it stalled. See firmware/README.md. It also adds **single-joint
power**, so a bench test can power only the motor under test:

- `ENABLE <joint> [joint ...]` / `DISABLE <joint> [joint ...]` switch only those joints
  (`Z` = both Z drivers). With no joints they act on all drivers, as above. `enabled` stays 1
  while any driver is on. A single-joint `DISABLE` does **not** clear `homed`: the joints
  switched off lose their position, the others keep it, and arm_bench tracks which.
- `SEG` answers `DISABLED <joint> is off` if it would move a joint that is switched off.
- `STATUS` adds `power=<6 comma-separated 0/1>` (1 = all of that joint's drivers on).
- `STATUS` adds `stops=<6 comma-separated 0/1>` once a driver table is committed: each
  joint's endstop pin (its first driver's slot), raw, as `ENDSTOPS` prints it but answered
  in any state (arm_bench's endstop graph; firmware 0.9 after 2026-12-14).

The run build has none of this; the bridge doesn't use it.

### Connect sequence

`arm_bridge` (`_connect` in `arm_bridge/bridge.py`) runs these in order and stops at the first
error:

1. `HELLO`. `proto` must be in `protocol.SUPPORTED_PROTOCOLS` (3); every cap must be present;
   `min_seg_us` and `max_seg_us` must equal the protocol's; `joints` (if sent) must be the six
   in order.
2. `DRIVER` once per driver, in `arm.yaml` order, then `COMMIT <count>`. `BAD_STATE` means the
   board already holds a different table: reset it.
3. `LIMITS` for each joint. A joint's top speed must not exceed the board's `max_rate`.
4. `HOMECFG` and `HOMESG` for each joint with a `homing:` block, if `HELLO` said
   `homing=stall` (else the bridge logs that it can't home and the joints use Set home here).
   The homing speeds must not exceed `max_spin_rate`.

Power is separate: `ENABLE` (after `DRIVERS`, see the bring-up commands) turns the drivers on.
To set the board up by hand, `ros2 run arm_config arm_config_board_lines` prints the same
`DRIVER`, `COMMIT`, `LIMITS`, `HOMECFG` and `HOMESG` lines (with `-` for the seq) for pasting
into a serial terminal after `HELLO`.

### Errors

| Code | When |
|---|---|
| `BAD_CMD` | Unknown command, or a bring-up command while not `IDLE` |
| `BAD_ARGS` | Wrong number of arguments or not a number; a bad `DRIVER` or `COMMIT` value or table; a line over 120 characters |
| `BAD_STATE` | Not allowed in the current state (e.g. `SEG` while `HOMING`); `COMMIT` with a different table than the committed one; `HOME` before its `HOMECFG`/`HOMESG` |
| `NOT_CONFIGURED` | No driver table committed yet (`COMMIT`). Checked before the state and the other checks. Returned by `LIMITS`, `ENABLE`, `HOMECFG`, `HOMESG`, `HOME`, `SETPOS`, `SEG`, `GO`, and the bring-up `DRIVERS` and `SPIN` (bench: `SGSCAN`, `STALLSEEK`). Always works, before COMMIT too: `HELLO`, `STOP`, `STATUS`, `CLEAR`, `PING`, and `DRIVER`, `COMMIT`, `DISABLE` (IDLE or FAULT) and `END` (IDLE or RUNNING). `INFO`, `ENDSTOPS` and `HELP` work before COMMIT too, in IDLE only. |
| `NO_LIMITS` | Motion before `LIMITS` for every joint |
| `NOT_HOMED` | Motion before homing (D-33) |
| `DISABLED` | Motion with the drivers off |
| `QUEUE_FULL` | `SEG` with no free slot |
| `OUT_OF_LIMITS` | A segment target is outside a joint's limits |
| `TOO_FAST` | A segment needs a joint faster than its `max_rate` |
| `NO_ANSWER` | A driver didn't answer: `HOME` (motor power off?), or `DRIVERS` (some drivers) |

### Events

| Event | Meaning |
|---|---|
| `! DONE` | Queue finished after `END`; now `IDLE`. |
| `! STOPPED` | Finished ramping down after `STOP`; now `IDLE`. (`STOP` while already `IDLE` sends it at once.) |
| `! UNDERRUN` | Queue ran empty without `END`; ramped down; now `IDLE`. |
| `! WATCHDOG` | No message from the PC for 250 ms while moving; ramped down; now `IDLE`. |
| `! HOMED joint=<J> pos=<steps> searched=<steps> touches=<offsets from the median, or -> spread=<steps> hard=<n> base=<n> noise=<n>` | Homing finished: the joint's position now, how far the fast search went, each touch's offset from the median, their spread, how many stops the backstop caught (not the drop), and the last learned baseline and noise (−1: none; always for a gate, which also has `hard=0`). For a gate, each touch is the position where it tripped. |
| `! FAULT code=<CODE> [key=value...]` | Entered `FAULT`. `HOME_FAILED` adds `joint=`, `reason=` `no_stall` (nothing within `search`, or a touch went `2 × retouch`), `spread` (touches beyond `max_spread`), `low_baseline` (free-running reading under 30: raise `sgt`), `no_answer` (a driver went quiet) or `diag_high` (TMC2209 DIAG high before any stall); for a gate (D-40) `no_gate` (it never tripped within `search`, or a touch went `2 × retouch`), `gate_stuck` (it never cleared within `clearance`, or still blocked after a retreat: wrong `gate_blocked_reads`?) or `gate_wide` (read blocked through the 2 × `clearance` check behind the first trip: wrong `gate_blocked_reads`); and `pass=` (0 = the fast search), `searched=`, `spread=`, `base=`, `noise=`. |
| `! SG pass=<n> pos=<steps> sg=<reading[,second driver]> base=<n> thr=<n>` | `HOME … TRACE` / `SGSCAN`: one StallGuard reading (`base`/`thr` −1 while learning, and in scans). |
| `! TOUCH pass=<n> pos=<steps> how=drop\|hard\|gate` | `HOME … TRACE`: where a pass stopped and what caught it (`gate`: where the gate tripped; no `! SG` for gates). |

### Watchdog

While `RUNNING`, any received line feeds the watchdog (not while `HOMING`, D-38). The bridge polls
`STATUS` every 20 ms, so a frozen PC or a dropped USB link stops the arm within 250 ms
(D-32). The 250 ms is a starting value.

### Example run

```
> 1 HELLO                          < 1 OK q=64 proto=3 fw=0.8 queue=64 max_rate=40000 max_spin_rate=20000 watchdog_ms=250 min_seg_us=1000 max_seg_us=1000000 min_stall_ma=50 configured=0 homing=stall joints=THETA,Z,R,YAW,PITCH,FOCUS
> 2 DRIVER THETA THETA 7 5160 0 2000 8 < 2 OK q=64     (and 6 more DRIVER lines, from arm.yaml)
> 9 COMMIT 7                        < 9 OK q=64 drivers=7
> 10 LIMITS THETA -200000000 200000000 39933 < 10 OK q=64     (and the other 5 joints)
> 11 HOMECFG Z 1 3200 8000 40000 64000 36000 400 0 1600 < 11 OK q=64
> 12 HOMESG Z 0 1600 40 3 2 16 3 40 < 12 OK q=64
> 13 ENABLE                         < 13 OK q=64
> 14 HOME Z                         < 14 OK q=64
                                   < ! HOMED joint=Z pos=35600 searched=35984 touches=-8,0,16 spread=24 hard=0 base=229 noise=10
> 15 SETPOS 0 35600 0 0 0 4000      < 15 OK q=64     (the other joints: "Set home here"; now homed)
> 16 SEG 400000 1200 35600 0 0 0 4000 < 16 OK q=63  (move to the path's start)
> 17 SEG 20000 1215 35603 0 0 0 3990 < 17 OK q=62   (path points...)
> 40 GO                            < 40 OK q=62
> 41 STATUS                        < 41 OK q=62 state=RUNNING configured=1 homed=1 enabled=1 limits=1 pos=... seg=16 found=0,1,0,0,0,0
   ... SEG / STATUS until the path is sent ...
> 900 END                          < 900 OK q=20
                                   < ! DONE
```

---

## 5. Firmware build order

Each step is testable on its own before the next. Status in brackets.

1. **Board bring-up:** USB serial, clock check (`INFO`). [v3 has run on the arm (2026-12-11),
   so USB serial and the protocol work; the clock check (`INFO`) is not recorded separately].
   No LED blink: the Octopus status LED pin (PA13) is also the SWD debug pin. Ported to the
   F446 (D-34); compiles in Arduino IDE.
2. **Driver communication:** read back the version register from every TMC5160 and
   TMC2209 (`DRIVERS`). Proves the jumpers and wiring before anything moves.
   [v3 has run on the arm (2026-12-11). The bridge sends `DRIVERS` before each `ENABLE`, but
   no separate read-back check is recorded]
3. **One motor spins** from a serial command (`SPIN`). [code written, not yet tested]
4. **All axes in sync,** including both Z motors, through a timer interrupt and segment queue.
   [code written: protocol v1 and a 50 kHz Bresenham step generator, in the firmware sketch
   (now `firmware/arm_firmware_v3/arm_firmware_v3.ino`). Unit-tested on the PC and run
   against `arm_bridge` while the firmware was a PlatformIO project; those PC builds were
   removed with D-02's revision. v3 has run on the arm (2026-12-11) with `arm_bridge`'s segments;
   per-axis sync, including both Z motors, is not separately recorded]
5. **Homing.** [Z, R and Focus by StallGuard (D-38, D-36): `HOMECFG`/`HOMESG`/`HOME
   <joint> [TRACE]` in `firmware/arm_firmware_v3`, fake board, bridge, the editor's Home ▾
   menu and arm_bench's Homing tab written and tested against the fake board; not yet run on
   the arm. Theta, Yaw, Pitch to optical gates (D-40): `HOMEGATE`, firmware 0.9, fake board
   and bridge written and tested against the fake board; not yet run on the arm]
6. **Safety:** `STOP`, watchdog, soft limits, e-stop input.
7. **`arm_bridge`** package and the WSL usbipd / udev setup. [`arm_bridge` and the fake
   board written and tested against each other (`preview.launch.py arm:=fake`); udev rule
   not yet written]
8. **Connect `camera_path_ik`:** send timed points; RViz shows the real positions.
   [done against the fake board (and the since-removed firmware simulator): `ik_node` publishes
   `/camera_path/trajectory` (D-09), the editor panel has an Arm row (now the Arm bar), and a
   separate Manual jogging window moves one joint at a time (`/arm/move_joint`)]

---

## 6. Open questions

| # | Question | Related |
|---|---|---|
| Q1 | Motor models, currents, step angles | D-14 |
| Q2 | Transmission for each joint | D-15 |
| Q3 | How Z holds when unpowered (belt-driven): brake, worm gearbox, or counterbalance? (mechanical team) | D-31 |
| Q4 | Add a physical e-stop? If so, what does it cut, and how is the board logic powered? | D-30 (deferred) |
| Q5 | ~~Can the mechanical team use half-vane flags?~~ No: small tabs (D-40) | D-28 |
| Q6 | ~~Homing direction for Theta, Yaw, Pitch~~ Clockwise / camera down (D-40) | D-25 |
| Q7 | Optical endstop output when blocked (HESAI A110, 5 V): check with `ENDSTOPS`, set `gate_blocked_reads` | D-24 |
| Q11 | Where does each gate trip (`gate_at`) and what are the measured steps_per_unit? (the calibration tool) | D-40 |
| Q8 | Confirm the ⚠ Verify items against the Octopus Pro manual and driver datasheets | D-10, D-13, D-20, D-24 |
| Q9 | Which lens focal length do we have? Lens gear and motor pinion tooth counts? | D-35 |
| Q10 | Where is Z's top hard stop (arm.yaml `stop_at`, now the soft max 0.45 m)? Which `sgt`, `drop`, speeds and current home Z, R and Focus reliably (arm_bench's Homing tab)? | D-38 |

---

## Change log

| Date | Change |
|---|---|
| 2026-11-01 | Created. Recorded architecture, driver/power, homing and safety decisions. |
| 2026-11-01 | Decided buffering (D-05), text protocol + options (D-07), belt Z (D-17), one Z switch (D-21), homing order (D-22), optical endstops (D-23). E-stop deferred (D-30). Z hold options updated for belt drive (D-31). |
| 2026-11-01 | Unit conversion on PC (D-06). Homing order changed to Pitch, Yaw, Theta, Z, R (D-26 supersedes D-22); Z homes up, R homes outward (D-25); rest-position startup (D-27); half-vane flags proposed (D-28). Z hold assigned to mechanical team. |
| 2026-11-01 | StallGuard added as a homing backup (D-29), then deferred: not in the first firmware. |
| 2026-11-01 | Slot assignment decided (D-16). Bring-up firmware added in `firmware/` (build steps 1–3, untested on hardware). |
| 2026-11-01 | Bridge gets the whole timed path (D-09). Serial protocol v1 specified (section 4). `arm_bridge` and fake board built; sections renumbered (build order is now 5, open questions 6). |
| 2026-11-01 | Build step 4 written (firmware `lib/arm_core`: protocol v1, step generator, ramp-down, watchdog), with PC unit tests and a simulator. Manual jogging window added. |
| 2026-11-05 | Board changed to the STM32F446 Octopus, flashed from Arduino IDE (D-34). Pin map, clock and TMC5160 sense resistor (0.075 Ω) updated. |
| 2026-11-07 | Firmware moved to one Arduino sketch, `firmware/arm_firmware/arm_firmware.ino` (D-02 revised); PlatformIO, the PC unit tests and the firmware simulator (`arm:=sim`) removed. |
| 2026-11-07 | Lens focus added as a sixth axis, `FOCUS` on Driver6 (D-35); serial protocol v2. Focus homing by stall detection proposed (D-36). |
| 2026-11-07 | Microstepping and chopper modes recorded (D-37); interpolation set explicitly in the firmware. |
| 2026-11-07 | Yaw, Pitch and Focus transmissions recorded from the CAD and McMaster parts (D-15); `arm.yaml` updated. |
| 2026-11-07 | Slots reassigned (D-16): Focus/Pitch/Yaw on Driver1–3, R/Z2/Z1/Theta on Driver4–7; endstops moved to match each slot (Focus's stall input is now STOP_1). |
| 2026-11-07 | Pitch and Focus swapped (Pitch on Driver1, Focus on Driver2). Firmware now derives each endstop from its driver's slot. Every driver on one 24 V supply (D-13). |
| 2026-12-08 | Pitch and Focus swapped back to match the real wiring (Focus on Driver1, Pitch on Driver2; the 11-07 table had them the wrong way round). Focus's DIAG jumper and stall input move to Driver1 / STOP_1. |
| 2026-12-08 | Z and R home by StallGuard2 into hard stops, Z up and R in, one joint at a time (D-38; supersedes D-20/D-21/D-25 for Z and R). Protocol: `HOMECFG`, `HOME <joint>`, `STATUS found=`, `HELLO homing=stall`, `NO_ANSWER`; no watchdog while homing. Firmware v3 0.7. |
| 2026-12-08 | Stall detection made relative (learned baseline, drop, filter, confirm) with a fast search then 3 slow touches (median, spread check); Focus homing built on it (D-36). Protocol: `HOMECFG` reshaped (fast_rate, retouch; sgt/current moved), new `HOMESG`, `HOME <joint> TRACE`, bench `SGSCAN`; events `SG`, `TOUCH`, `SCANNED`; `HOMED`/`HOME_FAILED` fields. arm_bench Homing tab. Firmware v3 0.8. |
| 2026-12-11 | Protocol v3 firmware proven on the arm; the v2 sketch `firmware/arm_firmware/` removed (its Pitch/Focus slots predated the 12-08 fix). `arm_bridge` and the fake board drop protocol v2. The driver table now lives only in arm.yaml (D-16). |
| 2026-12-11 | Docs brought up to date with protocol v3 and arm_config: D-39 one source of truth for hardware config; section 4 is now v3 (DRIVER, COMMIT, NOT_CONFIGURED, HELLO caps, connect sequence); D-06, D-14, D-35, D-37, sections 1–2 updated. |
| 2026-12-12 | Theta, Yaw and Pitch home to optical gates with small tabs, clockwise / camera down, one at a time (D-40; D-20, D-23, D-24, D-25, D-28 updated). Protocol: `HOMEGATE`, `HELLO homing=stall,gate`, `HOME_FAILED reason=no_gate\|gate_stuck\|gate_wide`. arm.yaml: `gate_blocked_reads`, `method: gate` blocks. Firmware v3 0.9. |
