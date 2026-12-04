# UI tidy-up: one launch command, a start-up window, Planner / Controller tabs

Agreed 2026-12-03.

## Goals

- One command: `ros2 launch camera_path_ik preview.launch.py`, with no arguments.
- Choices are made in windows, not on the command line.
- The editor is calmer: an always-visible Arm bar and two tabs, Planner and Controller, that
  you can swap between at any time.
- The steps needed before the controller moves the arm are shown in the app, not memorised.

## Decisions

| Question | Decision |
|---|---|
| Where is the arm chosen? | In the start-up window only. Changing it needs a relaunch, because it means a different bridge and board. |
| Arm choices | **Simulator only** (RViz, no board; was `arm:=none`), **Simulated arm** (`fake_board`), **Real arm** (Octopus, with a port). |
| Planner vs Controller | Tabs in the editor, swappable at any time. The start-up window only picks which one opens first. |
| Controller input | Chosen in the Controller tab: **Xbox controller** or **Simulated (keyboard)**. It can change at any time, so it is not in the start-up window. |
| Scripting | Launch arguments still work and skip the window, for example `arm:=fake tab:=controller`. |

## Start-up window

It asks for the Arm (with a port for the real arm), the tab to open in, and has an Advanced
section (sample period, aim-arrow spacing, free spin). Its choices are remembered in
`~/.config/camera_path/startup.json`, so normally you just press Start. Cancel ends the launch.

It runs as a separate process (`python3 -m camera_path_editor.startup_dialog`). It prints its
choices as JSON, which the launch file reads before starting any node.

## Launch

- `arm:=ask` (the default) shows the start-up window. `arm:=none|fake|serial` skips it.
- With an arm, these always start:
  - `arm_teleop`;
  - the Xbox reader: `xinput_pad` on WSL (where the kernel has no Xbox driver), `joy_node`
    otherwise.
- The keyboard pad is no longer a separate window. It is drawn in the Controller tab.
- The `jog:=` argument is removed.

## Input switching

- The Xbox reader publishes `/joy` and the keyboard pad publishes `/joy/keyboard`.
- `arm_teleop` subscribes to both and uses only the input named on `/arm_teleop/input`
  (String, latched: `controller` or `keyboard`).
- Changing the input locks the pad, so the new input starts locked.

## Editor layout

- **Arm bar**, at the top, shown whenever an arm was chosen:
  - status (state, homed, motors);
  - Motors on/off, Home, and Stop (Esc);
  - Clear fault, shown only when there is a fault;
  - an **Arm ▾** menu with Set home here (bench), Clear fault, and Joint jogging… (renamed from
    "Manual jogging").
- **Planner tab:**
  - path toolbar (Load, Save, Add, Insert, Delete, Up, Down, S-curve, Show ▾);
  - the table;
  - the playback bar, with **Run on arm** at its end.
- **Controller tab:**
  - input choice, and whether the Xbox controller is connected;
  - the lock state;
  - a readiness checklist, with the first unmet step in bold: board connected → motors on →
    homed → jog on → controller connected → unlocked (press B);
  - a live readout of the jog command;
  - the keyboard pad, drawn inline, when Simulated is chosen.

## Tab rules

- Jogging follows the tab: the Controller tab means Jog on, any other tab means Jog off. The
  separate "Jog on" button is gone.
- Leaving a tab while a path runs on the arm asks "Stop the run?" first.
- With Simulator only, the Controller tab explains that no arm is connected.

## Build order

1. Start-up window and the new launch file.
2. Input switching in `arm_teleop`, with the keyboard pad made embeddable.
3. Editor: Arm bar, Arm ▾ menu, Planner and Controller tabs, jogging that follows the tab, and
   the readiness checklist.
