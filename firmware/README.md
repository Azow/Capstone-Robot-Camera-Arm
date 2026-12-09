# Arm firmware (Octopus, STM32F446ZE)

Firmware for the BigTreeTech Octopus with the STM32F446ZE (Octopus V1.1 / Pro V1.0 pin set)
that drives the arm's stepper motors.
Design decisions are in [`../docs/control_system_decisions.md`](../docs/control_system_decisions.md).

**Status: protocol v1 and the step generator (build step 4), untested on hardware.** The
board speaks the serial protocol (decisions doc, section 4) that `arm_bridge` uses, queues
timed segments, and steps every joint from a 50 kHz timer interrupt. The bring-up commands
(`INFO`, `DRIVERS`, `ENDSTOPS`, `SPIN`) are still there for testing by hand. Homing (step 5):
the v3 sketch homes Z, R and Focus by StallGuard into their hard stops (`HOMECFG`, `HOMESG`,
`HOME <joint>`, D-38 / D-36; see "Stall homing" below), untested on the arm. The other joints: `SETPOS`
("Set home here"). The v2 sketch can't home.

## Two sketches: v2 and v3

| Sketch | Protocol | Driver table (slots, types, currents, microsteps, invert_dir) |
|---|---|---|
| `arm_firmware/` | v2 | compiled in (`kDrivers`): change it by editing and reflashing. The known-working version. |
| `arm_firmware_v3/` | v3 | **none in the sketch**: `arm_bridge` sends it from `src/arm_config/config/arm.yaml` when it connects (`DRIVER ...`, `COMMIT n`), then `LIMITS`. |

`arm_bridge` talks to either: it reads `proto=` from `HELLO` and only sends the driver table
to v3. The v3 sketch:

- keeps every driver disabled, and answers `NOT_CONFIGURED` to `LIMITS`, `ENABLE`, `HOME`,
  `HOMECFG`, `HOMESG`, `SETPOS`, `SEG`, `GO`, `DRIVERS`, `SPIN`, `STALLSEEK` and `SGSCAN`,
  until a table is committed.
  `HELLO`, `STATUS`, `PING`, `INFO`, `ENDSTOPS` (by `STOP_n` until then), `STOP`, `CLEAR` and
  `DISABLE` always work;
- fixes the table at the first `COMMIT` until reset. Re-sending the same table (a bridge
  restart) is OK; a different one answers `BAD_STATE`: **reset the board after changing
  anything in arm.yaml's `drivers`, `microsteps` or currents**;
- reports its caps in `HELLO` (`max_rate`, `max_spin_rate`, `watchdog_ms`, `min_seg_us`,
  `max_seg_us`, `min_stall_ma`, `configured`, `homing`, `joints`), so the PC keeps no copy
  of them. `homing=stall` tells `arm_bridge` to send each joint's `HOMECFG` and `HOMESG`.

To drive the v3 board by hand, paste the output of
`ros2 run arm_config arm_config_board_lines` into the serial terminal first.

### v3 hardware check (not run yet)

1. Flash `arm_firmware_v3`.
2. `HELLO` shows `proto=3 ... configured=0`; `ENABLE` answers `NOT_CONFIGURED`.
3. Paste `arm_config_board_lines`; `COMMIT` answers `OK ... drivers=7`.
4. With motor power on, `DRIVERS` lists every driver `ok`.
5. `ENABLE`, then `SPIN` each joint a little: right motor, right direction.
6. `ENDSTOPS` maps the Z switch to `Z` (Z1's slot 6) and FOCUS to its DIAG.
7. Start `arm_bridge`: it connects and configures (log: `Connected to the board`).
8. Kill and restart it: it reconnects without a reset.
9. Reset the board: the bridge configures it again.

### Stall homing (Z, R and Focus, D-38 / D-36)

The settings are each joint's `homing:` block in arm.yaml (its header explains every key);
arm_bridge sends them as `HOMECFG` (the moves) and `HOMESG` (the detector); print them with
`ros2 run arm_config arm_config_board_lines`. `HOME Z` / `HOME R` / `HOME FOCUS` (or the
editor's Home ▾ menu):

1. clearance away from the stop, if set (R and Focus may start against theirs);
2. **fast search** toward the stop at `fast_speed` until a stall (at most `search`);
3. `touches` × (retreat `retouch`, approach at `speed`), each stopping at a stall;
4. position = `stop_at` at the median touch; touches spread over `max_spread` = fail;
5. back off `backoff`.

A **stall** is a drop: every approach learns the free-running StallGuard reading first
(`learn` readings, once at speed + 60 ms), then stops when the average of `filter` readings
sits below baseline − max(`drop` × baseline, 4 σ) for `confirm` averages. Backstops: a 0
reading or the stall flag (TMC5160), the DIAG pin (TMC2209). `sgt` just places the
free-running reading mid-range (TMC5160 SGT; for Focus's TMC2209 it is SGTHRS, the DIAG
backstop level, 2 × SGTHRS).

Ends with `! HOMED joint pos searched touches spread hard base noise` or
`! FAULT code=HOME_FAILED joint reason=no_stall|spread|low_baseline|no_answer|diag_high ...`.
`STOP` aborts it. `HOME <joint> TRACE` also streams `! SG` (each reading) and `! TOUCH`
(each stop). Z and R read StallGuard over SPI, so their DIAG jumpers stay **off**; Focus
reads it over UART and needs Driver1's DIAG jumper **fitted** (STOP_1).

**Tune it with arm_bench's Homing tab** (`ros2 run arm_bench motor_test`, bench build):

1. Power only the joint (it may start anywhere). **R first** (no gravity), then Focus, then Z
   once its top stop is measured and `stop_at` (and the soft `max` below it) are set.
2. TMC5160 (Z, R): **Auto sgt** (scans away and back, binary search for a free-running
   reading of 300..500). Put it in the `sgt` box.
3. **Home (trace)**. The plot lines every pass up at its stopping point: the reading should
   sit flat, then fall well under the dashed threshold just before 0, and the touches should
   land on each other. Watch for:
   - stops before the real stop, "homed" anyway: a wrong home! (`drop` too shallow, or
     `learn`/`filter` too short for the noise; the touch spread usually shows it);
   - "caught by the backstop" in the result: the drop came late (lower `drop`, `filter` or
     `confirm`, or slow `speed`);
   - `low_baseline`: raise `sgt` (TMC5160);
   - `diag_high` (Focus): DIAG jumper missing, or SGTHRS so high DIAG is already set.
4. The tab suggests `drop`, `max_spread` and (Focus) `sgt`; try them from the boxes, then
   copy what works into arm.yaml by hand. Repeat from a few starting points: `pos=` should
   repeat to a step or two.

Scans (**Scan toward/away**) are bench-build `SGSCAN` moves that just stream readings, for
the free-running level (e.g. Z going down vs up).

## Bench build and run build

`#define BENCH_TESTS` near the top of the sketch (Settings) picks which firmware you flash:

- `1`, the **bench build**: everything plus the bench test commands: `STALLSEEK` (the focus
  stall test that arm_bench's motor_test window runs; it can drive a motor into a hard stop
  on purpose), `SGSCAN` (the Homing tab's StallGuard scans) and single-joint power (`ENABLE THETA`, `DISABLE Z YAW`, and `power=` in
  `STATUS`) so a test powers only the motor under test. The run build leaves them out.
- `0`, the **run build**: for running paths on the arm.

`INFO` prints `build=bench` or `build=run`. It is one sketch with a switch, not two copies,
so pins, currents and the protocol can't drift apart between the two.

## Files

The whole firmware is one Arduino sketch, `arm_firmware/`:

| File | What it is |
|---|---|
| `arm_firmware/arm_firmware.ino` | All the firmware. Section 1 (Settings) is which joint is on which slot, driver type, current and microsteps; the comment at the top lists the other sections. |
| `arm_firmware/build_opt.h` | Compiler flag Arduino IDE has no menu for: the board's 12 MHz crystal. Keep it next to the `.ino`. |

## Slot assignment (D-16)

| Slot | Joint | Driver | Supply | Mode jumpers | Endstop |
|---|---|---|---|---|---|
| Driver0 | spare | | | | STOP_0 spare (e-stop later) |
| Driver1 | Focus | TMC2209 | 24 V | UART | STOP_1 = its DIAG (stall), jumper fitted |
| Driver2 | Pitch | TMC2209 | 24 V | UART | STOP_2 |
| Driver3 | Yaw | TMC2209 | 24 V | UART | STOP_3 |
| Driver4 | R | TMC5160T Pro | 24 V | SPI | STOP_4 |
| Driver5 | Z2 | TMC5160T Pro | 24 V | SPI | none (STOP_5 spare) |
| Driver6 | Z1 | TMC5160T Pro | 24 V | SPI | STOP_6 (the Z switch) |
| Driver7 | Theta | TMC5160T Pro | 24 V | SPI | STOP_7 (DIR is PA14 = SWD clock) |

The firmware reads each joint's endstop from its first driver's slot (`jointEndstop()`), so
moving a joint to another slot in `kDrivers` moves its endstop with it.

## Before the first power-on

Check all of these against the BTT Octopus manual for this board.

- [ ] **Every driver slot is powered from 24 V** (D-13). Nothing goes above about 28 V:
      the TMC2209s (and the plain Octopus V1.1) are rated only to about 29 V.
- [ ] A large capacitor (≥1000 µF, ≥35 V) across the motor supply: the NEMA 23s push
      voltage back onto the shared 24 V rail when they slow down.
- [ ] Each slot's mode jumpers match its driver: SPI for Driver4–7, UART for Driver1–3.
- [ ] DIAG jumpers removed on every slot except Driver1 (Focus), which keeps its DIAG
      jumper: focus will home by stall (D-36).
- [ ] Driver orientation in the sockets (EN pin to EN): a reversed driver is destroyed.
- [ ] `kRSense5160` in the `.ino`'s Settings section (0.075 Ω, from BTT's wiki) matches the sense resistors
      on the TMC5160T Pro (marked R075; an R022 board needs 0.022). If the code's value is
      higher than the real one, the motors get more current than asked: 3.4x for R022.
- [ ] The Z carriage is supported: Z falls whenever its drivers are disabled (D-31).

## Build and flash (Arduino IDE)

### One-time setup

1. Arduino IDE: File > Preferences > Additional boards manager URLs, add
   `https://github.com/stm32duino/BoardManagerFiles/raw/main/package_stmicroelectronics_index.json`
2. Boards Manager: install **STM32 MCU based boards** (by STMicroelectronics).
3. Library Manager: install **TMCStepper** (by teemuatlut), version 0.7.3.
4. Install **STM32CubeProgrammer** (Arduino IDE calls it to flash).

### Tools menu

| Setting | Value |
|---|---|
| Board | STM32 MCU based boards > Generic STM32F4 series |
| Board part number | Generic F446ZETx |
| USB support | CDC (generic 'Serial' supersede U(S)ART) |
| Upload method | STM32CubeProgrammer (DFU), or (SWD) with an ST-Link |

The build stops with an error if the board or USB setting is wrong, or if `build_opt.h` is
missing.

### Flashing over USB (DFU)

Open `arm_firmware/arm_firmware.ino` (or copy the `arm_firmware/` folder to the computer that
flashes), then:

1. Motor power off. Fit the BOOT0 jumper, connect USB-C, press reset.
2. Sketch > Upload.
3. Remove the BOOT0 jumper and press reset.

The firmware starts at 0x08000000, so flashing replaces BTT's SD-card bootloader.

### Testing without the board

There is no PC build of the firmware. To test the ROS side without hardware, use the
Python fake board, which follows the same protocol:
`ros2 launch camera_path_ik preview.launch.py arm:=fake`.

## Connect from WSL

The board appears on Windows as a USB serial port. Attach it to WSL with
[usbipd-win](https://github.com/dorssel/usbipd-win), from an admin PowerShell:

```powershell
usbipd list                      # find the board's BUSID
usbipd bind --busid <BUSID>      # once
usbipd attach --wsl --busid <BUSID>   # every time it's plugged in
```

Then in WSL it shows up as `/dev/ttyACM0`:

```bash
picocom --echo --imap lfcrlf /dev/ttyACM0   # or Arduino IDE's Serial Monitor, line ending Newline
```

## Commands

One per line, not case-sensitive. A leading number is a sequence number, echoed in the
reply; leave it out when typing (the reply then starts with `-`). Every request gets exactly
one reply line, `<seq> OK q=<free slots> ...` or `<seq> ERR <CODE> q=<free slots> ...`.

The protocol commands (`HELLO`, `LIMITS`, `ENABLE`, `DISABLE`, `HOMECFG`, `HOME`, `SETPOS`,
`SEG`, `GO`, `END`, `STOP`, `STATUS`, `CLEAR`, `PING`) are specified in section 4 of the
decisions doc.
Bring-up commands, only while IDLE:

| Command | What it does |
|---|---|
| `HELP` | List commands |
| `INFO` | Firmware version, CPU clock (should be 180000000 Hz), and `tick_max`: the longest step interrupt since boot, in CPU cycles. It must stay well under `tick_budget` (3600) during a fast move on every joint. |
| `DRIVERS` | Configures every driver and checks it answers. Needs motor power. Run again after motor power is cycled (drivers forget their settings). |
| `SPIN <joint> <steps> [rate]` | Move one joint at a constant rate (steps/s, default 400, no acceleration). Negative steps reverse. Type anything to abort. Needs `ENABLE`; clears `homed`. |
| `ENDSTOPS` | Raw endstop levels (pulled up: 1 = high, also what a disconnected sensor reads) |
| `STALLSEEK FOCUS <steps> <rate> <sgthrs> <current_ma>` | **Bench build only.** Turn focus up to `<steps>` (signed) at a constant `<rate>` steps/s (max 20000), at `<current_ma>` (50..run current), until the TMC2209's StallGuard trips (`SG_RESULT <= 2 x sgthrs`, read on the DIAG pin STOP_1). DIAG is ignored for the first 100 ms. Prints `SG t=<ms> steps=<n> sg=<SG_RESULT>` about every 25 ms, then `OK result=stall\|limit\|aborted steps=<signed> t_ms=<ms> sg_min=<n>`. Type anything to abort. Needs `ENABLE` and `DRIVERS`; keeps the position (and `homed`); puts the run current back after. |

`ENABLE` / `DISABLE` switch **all** drivers. **Z falls when disabled unless supported.**

Joints: `THETA Z R YAW PITCH FOCUS` (FOCUS is the lens focus motor on Driver1, D-35).

## First test, in order

1. USB only, no motor power: `PING`, then `INFO` (checks the clock setup: `sysclk=180000000`).
2. `ENDSTOPS` while blocking/unblocking each optical gate by hand: note which level means
   blocked, for D-24.
3. Motor power on: `DRIVERS`. Every driver should report its version (TMC5160 `0x30`,
   TMC2209 `0x21`). `NO ANSWER` = motor power off, wrong mode jumpers, or wrong slot.
4. One motor, joint free to move or disconnected from the mechanism:
   `ENABLE`, then `SPIN YAW 3200 400` (one turn at 16 microsteps, 200-step motor).
5. Z only with the carriage supported: `SPIN Z 400 200`. Check both motors turn the same
   way; if not, set `invert_dir` on Z2 in the Settings section.
6. The step generator, by hand: `HELLO`, `LIMITS` for all six joints (e.g.
   `LIMITS YAW -3200 3200 4000`), `SETPOS 0 0 0 0 0 0`, `SEG 200000 0 0 0 640 0 0`, `END`,
   `GO`: Yaw turns a fifth of a turn in 0.2 s, then `! DONE`. Keep hand-typed moves under
   0.25 s: the watchdog stops a move when nothing arrives from the PC for 250 ms.
7. Then from ROS: `ros2 launch camera_path_ik preview.launch.py arm:=serial port:=/dev/ttyACM0`.

The currents in the Settings section are about 70-75% of each motor's rated current (D-14).
