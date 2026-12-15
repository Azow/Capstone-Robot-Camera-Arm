"""The Home & offset tab's logic (home_offset_panel.py is the page): home one joint by its
arm.yaml homing, jog it to the origin (the pose the arm starts in in RViz, every joint at 0),
and read off the offset that puts the origin there: homing: gate_at (gate joints) or stop_at
(stall joints). Works with the run build and the bench build (HOME, moves and SETPOS only).

After HOME the board counts the stop or gate as arm.yaml's stop_at/gate_at. Jogged to the
true origin, the board reads p there; the new value is stop_at - p (calibrate.origin_offset).
That holds while the count is the one this HOME set: another HOME of the joint (the Homing
tab or the Calibrate box), the Calibrate box's Set origin here, Set lower here or Set zero
here re-reference it. A HOME from another tab is noticed (the reading is then dropped); the
others aren't: Home again here after using them.

Double home (Z, FOCUS; for testing): HOME into the homing stop, then into the stop at the
other end. Both stops are then known in the count that first HOME set (the homing stop is
stop_at), so the far stop reads as a position and the travel is the distance between.
  Z (bench build, it needs SGSCAN): the far half drives down (SGSCAN, ends at the stall) into
      the bottom stop, a single approach, so it is the rougher of the two. The joint is left
      at the bottom: Use this as the origin there gives the stop_at that makes it 0.
  FOCUS (TMC2209: SGSCAN would stop only on the DIAG pin): the far half is a second HOME the
      other way (arm.yaml's homing, direction reversed, no clearance), with the learned-
      baseline drop and the touches, as accurate as the first. Its stop is put back into the
      first HOME's count (calibrate.home_trip, then SETPOS), and arm.yaml's homing values are
      sent again. The joint is left beside the far stop.

Turn scan (THETA, YAW: calibrate.FULL_TURN; turn_scan.py): a fast clockwise pass finds the
gate, then 3 measured turns (counterclockwise, clockwise, counterclockwise), each fast round
the turn and slow for 10 deg either side of the gate, then a fast unwind back to the start,
reading the gate from STATUS's stops= (bench build) on the way. No HOME: a count from an
earlier HOME is kept. Gives steps_per_unit (= mean steps per turn / 2 pi). After pasting a new
steps_per_unit, find gate_at again: it is in rad, so it depends on it.

Nothing here writes arm.yaml: the value comes as YAML to paste. The board only gets a new
value at connect, so after pasting rebuild arm_config (the installed copy is what loads) and
restart arm_bench (and the main app), then Home and Go to origin to check that the joint
lands on the start pose.
"""

import math
from dataclasses import dataclass

from arm_bridge import protocol as p

from arm_bench import calibrate, turn_scan

DOUBLE_HOME = ('Z', 'FOCUS')   # joints with the Double home button (both stops)


@dataclass(frozen=True)
class Bounds:
    """A double home's result, joint units in the count HOME set."""
    top: float             # the homing stop (= arm.yaml's stop_at); Z: its top
    bottom: float          # the stop at the other end; Z: its bottom

    @property
    def travel(self):
        return abs(self.top - self.bottom)


class HomeOffset:
    """Home one joint, then give the offset for wherever it is jogged. tick() from the
    window's timer."""

    def __init__(self, bench, calibrator=None):
        self.bench = bench
        self.calibrator = calibrator   # the Calibrate box's: its marks follow a HOME here
        self.run = None                # the HOME TRACE in progress (homing_tune.Run)
        self.run_joint = None
        self.homed = set()             # joints whose count is the one a HOME here set
        self.frozen = {}               # joint index -> the offset "Use this as the origin" kept
        self._last_run = {}            # joint index -> the HOME here that set its count
        self.message = ''
        self.failed = False
        self.double = None             # joint index while a double home runs
        self.scanning = False          # ...and it is on its way down (Z)
        self.far = None                # ...and it is homing the other way (FOCUS): its stop_pos
        self.bounds = {}               # joint index -> Bounds of its last double home
        self.turn = None               # the turn_scan.TurnScan in progress
        self.turn_results = {}         # joint index -> calibrate.Result (steps_per_unit)
        self.turn_scans = {}           # joint index -> its last turn_scan.TurnResult

    def joint(self, joint_index):
        """arm.yaml as written (its homing values are what HOME used)."""
        return self.bench.arm_config.joints[joint_index]

    @property
    def busy(self):
        return self.run is not None or self.turn is not None

    def _say(self, message, failed=False):
        self.message = message
        self.failed = failed
        self.bench.log(f'Home & offset: {message}')

    # ----- actions ---------------------------------------------------------------------

    def home(self, joint_index):
        """HOME (with TRACE, for the Calibrate box's marks) using arm.yaml's homing values."""
        if self.busy:
            return False, 'Already homing'
        j = self.joint(joint_index)
        if j.homing is None:
            return False, f'{j.name} has no homing: block in arm.yaml'
        self.homed.discard(joint_index)
        ok, message = self.bench.home_trace(joint_index)
        if not ok:
            self._say(message, failed=True)
            return False, message
        self.run = self.bench.tune_run
        self.run_joint = joint_index
        self._say(f'Homing {j.name}...')
        return True, message

    def double_home(self, joint_index):
        """HOME into the homing stop, then into the far stop (tick()): Z by SGSCAN down,
        FOCUS by a second HOME the other way."""
        j = self.joint(joint_index)
        if j.name not in DOUBLE_HOME or j.homing is None or j.homing.method != 'stall':
            return False, f'Double home is for {", ".join(DOUBLE_HOME)} only'
        self.bounds.pop(joint_index, None)
        ok, message = self.home(joint_index)
        if ok:
            self.double = joint_index
            self._say(f'Double home: homing {j.name} into its homing stop...')
        return ok, message

    def _scan_down(self, joint_index):
        """The double home's second half: drive away from the homing stop until it stalls."""
        b = self.bench
        j = self.joint(joint_index)
        steps = -calibrate.board_dir(j) * math.ceil(
            j.homing.search * calibrate.SCAN_FACTOR * abs(j.steps_per_unit))
        try:
            b.bridge._read_status()       # the board is IDLE again after HOMED
        except Exception as e:   # noqa: BLE001 - LinkError, or not connected
            return False, f'No status: {e}'
        ok, message = b.sg_scan(joint_index, steps, stop=True)
        if not ok:
            return False, message
        self.run = b.tune_run
        self.run_joint = joint_index
        self.scanning = True
        self._last_run[joint_index] = self.run   # our own run: the count stays ours
        self._say(f'Double home: {j.name} is at the top; driving down to the bottom stop...')
        return True, ''

    def _far_by_home(self, joint):
        """The far half is a reversed HOME (TMC2209: SGSCAN stops only on DIAG)."""
        return joint.drivers[0].type == 'TMC2209'

    def _home_far(self, joint_index):
        """FOCUS's far half: HOME the other way with arm.yaml's homing reversed. Its stop is
        called the limit on that side (any value would do: _homed_far() shifts it back)."""
        b = self.bench
        j = self.joint(joint_index)
        h = j.homing
        far = j.limit_max if h.direction < 0 else j.limit_min
        try:
            b.bridge._read_status()       # the board is IDLE again after HOMED
        except Exception as e:   # noqa: BLE001 - LinkError, or not connected
            return False, f'No status: {e}'
        ok, message = b.home_trace(joint_index, {'direction': -h.direction, 'stop_at': far,
                                                 'clearance': 0.0})
        if not ok:
            b.reset_homing(joint_index)
            return False, message
        self.run = b.tune_run
        self.run_joint = joint_index
        self.far = j.to_steps(far)
        self._last_run[joint_index] = self.run   # our own run: the count stays ours
        self._say(f'Double home: {j.name} found its homing stop; homing the other way into '
                  'the far stop...')
        return True, ''

    def _homed_far(self, joint_index, run, stop_pos):
        """The reversed HOME finished: put the count back into the first HOME's (the board
        now calls the far stop stop_pos), send arm.yaml's homing again, keep the bounds."""
        b = self.bench
        j = self.joint(joint_index)
        b.reset_homing(joint_index)
        if run.result is None or run.result.name != p.HOMED:
            self.homed.discard(joint_index)
            return False, (b.bridge.message or 'The far home failed') + ': Home again'
        try:
            trip = calibrate.home_trip(run, stop_pos)   # the far stop, in the first count
            b.bridge._read_status()
        except Exception as e:   # noqa: BLE001 - ValueError, LinkError
            self.homed.discard(joint_index)
            return False, f'{e}: Home again'
        steps = list(b.steps)
        steps[joint_index] += round(trip - stop_pos)
        reply = b._request('SETPOS', *steps)
        if reply is None or not reply.ok:
            self.homed.discard(joint_index)
            return False, 'SETPOS refused: Home again'
        b.bridge._read_status()
        bounds = Bounds(top=j.homing.stop_at, bottom=j.to_units(round(trip)))
        self.bounds[joint_index] = bounds
        text = (f'{j.name}: homing stop {self._show(j, bounds.top)}, far stop '
                f'{self._show(j, bounds.bottom)}, travel {self._show(j, bounds.travel)}')
        throw = float((b.arm_config.lens or {}).get('throw_deg', 0)) if j.kind == 'focus' \
            else 0
        if throw:
            text += f' (lens.yaml throw_deg {throw:g})'
        return True, text + '.'

    @staticmethod
    def _show(j, value):
        return f'{value * 1000:.1f} mm' if j.unit == 'm' else f'{math.degrees(value):.2f} deg'

    def _scanned(self, joint_index, run):
        """The drive down finished: SETPOS the joint where it stopped (a stall makes the board
        forget it) and keep the bounds."""
        j = self.joint(joint_index)
        result = run.result
        if result is None or result.name != p.SCANNED:
            self.homed.discard(joint_index)
            return False, (self.bench.bridge.message or 'The drive down stopped') + \
                ': Home again'
        ok, message = self._setpos_here()
        if not ok:
            self.homed.discard(joint_index)
            return False, message
        if result.values.get('hard') != '1':
            gone = abs(float(result.values.get('moved', 0))) / abs(j.steps_per_unit)
            return False, (f'It went {gone * 1000:.0f} mm down without stalling: no bottom '
                           'stop found (check sgt, or the direction)')
        bounds = Bounds(top=j.homing.stop_at, bottom=j.to_units(int(float(result.values['pos']))))
        self.bounds[joint_index] = bounds
        return True, (f'{j.name}: top stop {bounds.top * 1000:.1f} mm, bottom stop '
                      f'{bounds.bottom * 1000:.1f} mm, travel {bounds.travel * 1000:.1f} mm. '
                      'It is at the bottom: Use this as the origin to make that 0.')

    def cancel(self):
        """Esc / STOP (the window sends the STOP): the HOME ends with STOPPED, which tick()
        reports. A turn measurement's queued moves are dropped."""
        if self.turn is not None:
            self.turn.stop()
            self._turn_done()
        elif self.run is not None:
            self._say('Stopping...')

    def measure_turns(self, joint_index, turns=turn_scan.SLOW_TURNS):
        """THETA, YAW: the turn scan (turn_scan.py), `turns` measured turns alternating
        from counterclockwise, for steps_per_unit. It ends where it started, so an earlier
        HOME's count stays good."""
        if self.busy:
            return False, 'Busy'
        scan = turn_scan.TurnScan(self.bench, joint_index, turns, known=self._known)
        self.turn_results.pop(joint_index, None)
        self.turn_scans.pop(joint_index, None)
        ok, message = scan.start()
        if not ok:
            # Keep it in self.message: the panel's tick() redraws its status from that, so
            # a message only returned would flash and vanish.
            self._say(f'Turn scan: {message}', failed=True)
            return False, message
        self.turn = scan
        self._say(scan.message)
        return True, ''

    def _turn_done(self):
        """The turn scan ended (done, failed or stopped): keep what it found."""
        scan, self.turn = self.turn, None
        i, j, b = scan.i, scan.j, self.bench
        if scan.result is not None:
            self.turn_scans[i] = scan.result
            self.turn_results[i] = turn_scan.to_result(j, scan.result)
        # The moves keep the count its HOME set: jog and offset can go on.
        run = scan.run
        if (run is not None and run.finished and run.result is not None
                and run.result.name == p.HOMED and b.position_known(i)):
            self.homed.add(i)
            self._last_run[i] = run
        result = self.turn_results.get(i)
        if scan.failed or result is None or not result.values:
            self._say(scan.message, failed=True)
            return
        self._say(f'{scan.message}: steps_per_unit {result.values[("steps_per_unit",)]:g} '
                  f'(arm.yaml {j.steps_per_unit:.4f})')

    def freeze(self, joint_index):
        """Use this as the origin: keep the offset for where the joint is now."""
        offset = self.offset(joint_index)
        if offset is None:
            return False, 'Home the joint first'
        self.frozen[joint_index] = offset
        return True, ''

    def unfreeze(self, joint_index):
        self.frozen.pop(joint_index, None)

    def set_home_here(self, joint_index):
        """Call where the joint is now 0 (the origin; FOCUS: the infinity stop), without
        moving or homing: SETPOS it to 0 and every other joint where it is. Then it can be
        jogged and read here as if a HOME had put it there."""
        if self.busy:
            return False, 'Busy'
        b = self.bench
        if b.moving:
            return False, 'Not while moving'
        try:
            b.bridge._read_status()
        except Exception as e:   # noqa: BLE001 - LinkError, or not connected
            return False, f'No status: {e}'
        steps = b.steps
        if steps is None:
            return False, 'Not connected'
        j = self.joint(joint_index)
        steps = list(steps)
        steps[joint_index] = j.to_steps(0.0)
        reply = b._request('SETPOS', *steps)
        if reply is None or not reply.ok:
            return False, 'SETPOS refused' if reply else 'No connection'
        b.bridge._read_status()
        b.stale.discard(joint_index)
        self.homed.add(joint_index)
        # tick() drops a joint whose latest HOME isn't the one that set its count: this is.
        self._last_run[joint_index] = b.tune_run
        self._say(f'{j.name}: home (0) set here, without moving. Jog from here.')
        return True, ''

    def go_origin(self, joint_index):
        """Move to 0 (the RViz start pose, as arm.yaml's offset now puts it)."""
        if joint_index not in self.homed:
            return False, 'Home the joint first'
        speed, accel = self.bench.jog_defaults(joint_index)
        target = self.bench.config.joints[joint_index].to_steps(0.0)
        ok, message = self.bench.move_to(joint_index, target, speed, accel)
        if not ok and message == 'Already there':
            return True, message
        return ok, message

    def jog(self, joint_index, delta):
        """delta in display units (mm or deg)."""
        if joint_index not in self.homed:
            return False, 'Home the joint first'
        speed, accel = self.bench.jog_defaults(joint_index)
        return self.bench.jog(joint_index, delta, speed, accel)

    # ----- readings --------------------------------------------------------------------

    def reading(self, joint_index):
        """Where the board says the joint is, joint units (m or rad), or None."""
        steps = self.bench.steps
        if joint_index not in self.homed or steps is None:
            return None
        return self.joint(joint_index).to_units(steps[joint_index])

    def offset(self, joint_index):
        """The offset (stop_at / gate_at) if the joint is at the origin now, or None."""
        reading = self.reading(joint_index)
        if reading is None:
            return None
        return calibrate.origin_offset(self.joint(joint_index), reading)

    def result(self, joint_index):
        """The frozen offset as a calibrate.Result (for snippet and check), or None."""
        if joint_index not in self.frozen:
            return None
        return calibrate.offset_result(self.joint(joint_index), self.frozen[joint_index])

    # ----- polling ---------------------------------------------------------------------

    def tick(self):
        b = self.bench
        if self.turn is not None:
            self.turn.tick()
            if self.turn.busy:
                self.message = self.turn.message
            else:
                self._turn_done()
            return
        # The count changed under us: a FAULT, a power-off, or another tab's HOME or scan of
        # this joint (the bench's latest run is then not the one that homed it here).
        for i in list(self.homed):
            if self.scanning and i == self.run_joint:
                continue     # the drive down's stall forgets it; _scanned() SETPOSes it
            other = (b.tune_run is not None and b.tune_run.joint == self.joint(i).name
                     and b.tune_run is not self._last_run.get(i))
            if not b.connected or not b.position_known(i) or other:
                self.homed.discard(i)
                self._say(f'{self.joint(i).name}: its count changed (another tab, a fault or '
                          'power-off): Home again', failed=True)
        run = self.run
        if run is not None and not b.connected:
            self.run = self.run_joint = None
            self._say('Disconnected while homing', failed=True)
            return
        if run is None or not run.finished:
            return
        i = self.run_joint
        self.run = None
        self.run_joint = None
        j = self.joint(i)
        if self.far is not None:
            stop_pos, self.far = self.far, None
            self.double = None
            ok, message = self._homed_far(i, run, stop_pos)
            self._say(message, failed=not ok)
            return
        if self.scanning:
            self.double = None
            self.scanning = False
            ok, message = self._scanned(i, run)
            self._say(message, failed=not ok)
            return
        if run.result is None or run.result.name != p.HOMED:
            self.double = None
            self._say(b.bridge.message or f'{j.name}: homing failed', failed=True)
            return
        ok, message = self._known(i)
        if not ok:
            self.double = None
            self._say(message, failed=True)
            return
        self._shift_calibrate_marks(i, run)
        self.homed.add(i)
        self._last_run[i] = run
        if self.double == i:
            ok, message = (self._home_far(i) if self._far_by_home(j) else
                           self._scan_down(i))
            if not ok:
                self.double = None
                self._say(f'Double home: {message}', failed=True)
            return
        # The bridge's text ends with the main app's advice for the other joints; here they
        # were just SETPOS'd where they are.
        text = (b.bridge.message or f'{j.name} homed').split(' The other joints:')[0]
        self._say(f'{text} Now jog to the origin.')

    def _known(self, joint_index):
        """After a HOME, the board knows only the joints it homed (homed=1 once every joint
        is known): SETPOS every joint where it is, so this one can be jogged (as Set lower
        here does on the bench). The homed joint's count is unchanged."""
        b = self.bench
        b.stale.discard(joint_index)
        if b.homed:
            return True, ''
        return self._setpos_here()

    def _setpos_here(self):
        """SETPOS every joint where it is: the board knows them all again."""
        b = self.bench
        try:
            b.bridge._read_status()
        except Exception as e:   # noqa: BLE001 - LinkError, or not connected
            return False, f'No status: {e}'
        now = b.steps
        if now is None:
            return False, 'Not connected'
        reply = b._request('SETPOS', *now)
        if reply is None or not reply.ok:
            return False, 'SETPOS refused' if reply else 'No connection'
        b.bridge._read_status()
        return True, ''

    def _shift_calibrate_marks(self, joint_index, run):
        """The HOME re-referenced the count: keep the Calibrate box's marks for this joint at
        the same physical places."""
        c = self.calibrator
        if c is None or joint_index not in c.cals:
            return
        j = self.bench.config.joints[joint_index]
        stop_pos = j.to_steps(j.homing.stop_at)
        try:
            trip = calibrate.home_trip(run, stop_pos)
        except ValueError:
            c.reset(joint_index)    # can't tell where they went: drop them
            return
        c.cal(joint_index).shift(stop_pos - trip)
