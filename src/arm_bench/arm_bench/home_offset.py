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

Nothing here writes arm.yaml: the value comes as YAML to paste. The board only gets a new
value at connect, so after pasting rebuild arm_config (the installed copy is what loads) and
restart arm_bench (and the main app), then Home and Go to origin to check that the joint
lands on the start pose.
"""

from arm_bridge import protocol as p

from arm_bench import calibrate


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

    def joint(self, joint_index):
        """arm.yaml as written (its homing values are what HOME used)."""
        return self.bench.arm_config.joints[joint_index]

    @property
    def busy(self):
        return self.run is not None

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

    def cancel(self):
        """Esc / STOP (the window sends the STOP): the HOME ends with STOPPED, which tick()
        reports. Nothing queued here to drop."""
        if self.run is not None:
            self._say('Stopping...')

    def freeze(self, joint_index):
        """Use this as the origin: keep the offset for where the joint is now."""
        offset = self.offset(joint_index)
        if offset is None:
            return False, 'Home the joint first'
        self.frozen[joint_index] = offset
        return True, ''

    def unfreeze(self, joint_index):
        self.frozen.pop(joint_index, None)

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
        # The count changed under us: a FAULT, a power-off, or another tab's HOME or scan of
        # this joint (the bench's latest run is then not the one that homed it here).
        for i in list(self.homed):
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
        if run.result is None or run.result.name != p.HOMED:
            self._say(b.bridge.message or f'{j.name}: homing failed', failed=True)
            return
        ok, message = self._known(i)
        if not ok:
            self._say(message, failed=True)
            return
        self._shift_calibrate_marks(i, run)
        self.homed.add(i)
        self._last_run[i] = run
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
