"""The bridge's logic: connect to the board, keep it configured, run paths, report.

No ROS here (bridge_node.py wraps it), so tests can drive it against the fake
board directly. Everything runs on one thread: call poll() regularly and the
command methods in between.
"""

import copy
import math
import time
from dataclasses import dataclass, field, replace

from arm_config import move_range

from arm_bridge import protocol as p
from arm_bridge.link import BoardLink, LinkError
from arm_bridge.planner import PlanError, plan_run

JOG_SEGMENT_US = 20000   # one jog step = one board segment

RECONNECT_PERIOD = 1.0   # s between connection attempts
MAX_SEGS_PER_POLL = 16   # so streaming never delays the STATUS poll (watchdog) for long
DRIVERS_TIMEOUT = 3.0    # s per line: DRIVERS talks to every driver, the TMC2209s slowly


@dataclass
class Run:
    segments: list           # (dur_us, steps)
    duration: float          # s, including the move to the start
    done_message: str = 'Path finished'
    sent: int = 0
    sent_time: float = 0.0   # s of run queued so far
    go_sent: bool = False
    end_sent: bool = False
    start_of: dict = field(default_factory=dict)   # SEG seq -> run time it starts, s


@dataclass
class HomeCycle:
    """The full homing cycle in progress (arm.yaml home_sequence; ArmBridge.home_all)."""
    steps: list                # arm_config.HomeStep
    k: int = 0                 # the step running
    waiting: str = None        # 'home' (HOMED of steps[k].joint) | 'move' (its DONE)
    stretched: set = field(default_factory=set)   # board names whose LIMITS are stretched
    homed: list = field(default_factory=list)     # URDF names homed so far


@dataclass
class Jog:
    """A live jog in progress (docs/controller_jog_plan.md, section 5)."""
    jogger: object             # arm_bridge.jog.Jogger, holding the commanded position
    go_sent: bool = False
    end_sent: bool = False     # every velocity reached zero; waiting for DONE
    sent: int = 0
    lowest_queue: int = None   # fewest segments left queued seen at a STATUS, once going


class ArmBridge:

    def __init__(self, config, port, log=print, clock=time.monotonic, jogger=None,
                 jog_lookahead=0.06, jog_timeout=0.15):
        """jogger: an arm_bridge.jog.Jogger for live jogging (None: jogging unavailable).
        jog_lookahead: s of jog queued on the board (the lag, and the hiccup it rides out).
        jog_timeout: s after which an unrefreshed jog request counts as all zeros."""
        self.config = config
        self.port = port
        self.log = log
        self._clock = clock
        self.link = None
        self._next_attempt = 0.0
        self.board = {}          # latest STATUS values
        self.positions = None    # latest positions, joint units, board order
        self.run = None
        self.progress = 0.0
        self.message = ''
        self._last_error = None
        self._jogger = jogger
        self.jog_lookahead = jog_lookahead
        self.jog_timeout = jog_timeout
        self.jog_enabled = False
        self.jog = None                    # the jog in progress
        self.jog_underruns = 0
        self._jog_request = ((0.0,) * 6, -1e9)   # (values, clock time received)
        self._jog_need_rest = True         # a new jog waits for an all-zero request first
        self._queue_size = 0               # the board's segment queue, from HELLO
        self.caps = {}                     # the board's caps from HELLO (p.CAPS keys)
        self.hello = {}                    # HELLO's values as sent (fw, homing, ...)
        self.proto = None                  # the board's protocol version
        self.homeable = []                 # board names of the joints HOME can home (D-38)
        self.sg_events = None              # a list: SG/TOUCH/SCANNED events are appended to it,
        #                                    and HOMED/FAULT/STOPPED too (how a trace ends)
        self.cycle = None                  # the full homing cycle in progress (HomeCycle)
        self._limits_to_restore = set()    # joints whose stretched LIMITS still need putting back

    # ----- connection --------------------------------------------------------

    @property
    def connected(self):
        return self.link is not None

    def _connect(self):
        link = BoardLink(self.port)
        try:
            hello = link.check('HELLO')
            proto = int(hello.values.get('proto', 0))
            if proto not in p.SUPPORTED_PROTOCOLS:
                raise LinkError(f'board speaks protocol {proto}, arm_bridge speaks '
                                f'{" or ".join(str(v) for v in p.SUPPORTED_PROTOCOLS)}')
            self.proto = proto
            self.caps = _caps(hello.values)
            for key, want in (('min_seg_us', p.MIN_SEGMENT_US), ('max_seg_us', p.MAX_SEGMENT_US)):
                if self.caps[key] != want:
                    raise LinkError(f'board has {key}={self.caps[key]}, the protocol says {want}')
            joints = hello.values.get('joints')
            if joints and tuple(joints.split(',')) != p.JOINTS:
                raise LinkError(f'board joints are {joints}, arm_bridge has {",".join(p.JOINTS)}')
            board_max = self.caps['max_rate']
            self._queue_size = self.caps['queue']
            self._send_driver_table(link)
            for j in self.config.joints:
                lo, hi = j.step_limits()
                rate = j.max_rate()
                if rate > board_max:
                    raise LinkError(f'{j.name} needs {rate} steps/s, the board tops out at '
                                    f'{board_max}; lower max_velocity in the config')
                link.check('LIMITS', j.name, lo, hi, rate)
            homeable = self._send_homing(link, hello.values.get('homing'))
        except LinkError:
            link.close()
            raise
        self.link = link
        self.homeable = homeable
        self.hello = dict(hello.values)
        self.log(f'Connected to the board on {self.port} '
                 f'(firmware {hello.values.get("fw", "?")})')
        self.message = 'Connected'

    def _send_driver_table(self, link):
        """DRIVER per driver, then COMMIT (protocol v3)."""
        rows = self.config.driver_rows()
        for row in rows:
            link.check('DRIVER', *row)
        reply = link.request('COMMIT', len(rows))
        if reply.ok:
            return
        if reply.code == p.BAD_STATE:
            raise LinkError('the board already has a different driver table (arm.yaml changed '
                            'since it was configured): reset the board')
        raise LinkError(f'COMMIT refused: {reply.code} {reply.message}'.strip())

    def _send_homing(self, link, methods):
        """HOMECFG and HOMESG (stall) or HOMEGATE (gate, D-40) for every joint with a `homing:`
        block whose method the board offers (HELLO's homing=, e.g. stall,gate). Returns the
        joints sent."""
        joints = [j for j in self.config.joints if j.homing]
        if not joints:
            return []
        offered = set((methods or '').split(',')) - {''}
        if not offered:
            self.log('This firmware cannot home (no homing= in HELLO): use Set home here')
            return []
        spin = self.caps['max_spin_rate']
        sent = []
        for j in joints:
            if j.homing.method not in offered:
                self.log(f'This firmware cannot home {j.urdf_name} ({j.homing.method} homing; '
                         f'it offers {",".join(sorted(offered))}): flash the current firmware')
                continue
            args = j.homecfg_args()
            if max(args[2], args[3]) > spin:
                raise LinkError(f'{j.name} homes at {max(args[2], args[3])} steps/s, the board\'s '
                                f'homing tops out at {spin}; lower its homing speeds in the config')
            for command, values in j.homing_requests():
                link.check(command, *values)
            sent.append(j.name)
        return sent

    def _disconnect(self, reason):
        if self.link:
            self.link.close()
        self.link = None
        self.board = {}
        self.homeable = []
        self.hello = {}
        if self.run:
            self.run = None
        self.jog = None
        self._jog_need_rest = True
        self._say(f'Lost the board: {reason}')

    def disconnect(self):
        """Close the port (poll() would connect again)."""
        if self.link:
            self._disconnect('closed')

    def _say(self, message):
        self.message = message
        self.log(message)

    # ----- the loop ----------------------------------------------------------

    def poll(self):
        """One cycle: (re)connect, stream segments, read the status and events."""
        if not self.link:
            now = self._clock()
            if now < self._next_attempt:
                return
            self._next_attempt = now + RECONNECT_PERIOD
            try:
                self._connect()
                self._last_error = None
            except LinkError as e:
                # Say it once, not every second.
                if str(e) != self._last_error:
                    self._last_error = str(e)
                    self._say(f'Waiting for the board on {self.port}: {e}')
                return
        try:
            self._stream()
            self._read_status()
            for event in self.link.take_events():
                self._on_event(event)
            self._restore_limits()
            self._jog_poll()
        except LinkError as e:
            self._disconnect(e)

    def _read_status(self):
        reply = self.link.check('STATUS')
        self.board = reply.values
        self.positions = self.config.to_units(p.parse_positions(reply.values['pos']))
        if self.run:
            seq = reply.values.get('seg', '0')
            if seq in self.run.start_of:
                self.progress = self.run.start_of[seq]

    def _stream(self):
        run = self.run
        if not run:
            return
        sent_now = 0
        while run.sent < len(run.segments) and self.link.free > 0 and sent_now < MAX_SEGS_PER_POLL:
            dur_us, steps = run.segments[run.sent]
            reply = self.link.request('SEG', dur_us, *steps)
            if not reply.ok:
                self._abort(f'The board refused segment {run.sent + 1}: '
                            f'{reply.code} {reply.message}'.strip())
                return
            # Run time at which this segment starts, for the progress readout.
            run.start_of[str(self.link.last_seq)] = run.sent_time
            run.sent_time += dur_us / 1e6
            run.sent += 1
            sent_now += 1
        # Start once the queue is full or the whole run is queued.
        if not run.go_sent and (self.link.free == 0 or run.sent == len(run.segments)):
            self.link.check('GO')
            run.go_sent = True
        if run.go_sent and not run.end_sent and run.sent == len(run.segments):
            self.link.check('END')
            run.end_sent = True

    def _abort(self, message):
        self.link.request('STOP')
        self.run = None
        self._say(message)

    def _on_event(self, event):
        if self.sg_events is not None and event.name in (p.HOMED, p.EVENT_FAULT, p.STOPPED):
            self.sg_events.append(event)
        if event.name in p.TRACE_EVENTS:
            if self.sg_events is not None:
                self.sg_events.append(event)
            if event.name != p.SCANNED:
                return
            self._say(f'Scan finished{" (stalled)" if event.values.get("hard") == "1" else ""}')
            return
        if self.jog:
            self._on_jog_event(event)
            return
        if event.name == p.DONE:
            message = self.run.done_message if self.run else 'Finished'
            if self.run:
                self.progress = self.run.duration
            self.run = None
            self._say(message)
        elif event.name in (p.STOPPED, p.UNDERRUN, p.WATCHDOG):
            was_running = self.run is not None
            self.run = None
            text = {p.STOPPED: 'Stopped',
                    p.UNDERRUN: 'Stopped: the PC fell behind (queue ran empty)',
                    p.WATCHDOG: 'Stopped: the board stopped hearing from the PC'}[event.name]
            if was_running or event.name != p.STOPPED:
                self._say(text)
        elif event.name == p.HOMED:
            self._say(self._homed_text(event.values))
        elif event.name == p.EVENT_FAULT:
            self.run = None
            self._say(self._fault_text(event.values))
        if self.cycle is not None:
            self._cycle_event(event)

    def _joint_of(self, values):
        try:
            return self.config.joint(values.get('joint', ''))
        except KeyError:
            return None

    def _distance(self, j, steps):
        value = abs(int(steps)) / abs(j.steps_per_unit)
        return f'{value * 1000:.1f} mm' if j.unit == 'm' else f'{math.degrees(value):.1f} deg'

    def _homed_text(self, values):
        j = self._joint_of(values)
        if j is None:
            return 'Homed'
        gate = j.homing is not None and j.homing.method == 'gate'
        text = (f'{j.urdf_name} homed: found its {"gate" if gate else "stop"} after '
                f'{self._distance(j, values.get("searched", 0))}')
        touches = values.get('touches', '-')
        if touches != '-':
            text += (f'; {len(touches.split(","))} touches within '
                     f'{self._distance(j, values.get("spread", 0))}')
        if not gate:
            text += (f' (StallGuard baseline {values.get("base", "?")} ± '
                     f'{values.get("noise", "?")}')
            hard = int(values.get('hard', 0) or 0)
            if hard:
                text += f'; {hard} caught by the backstop, not the drop: check the tuning'
            text += ')'
        if self.board.get('homed') != '1':
            text += '. The other joints: Arm ▾ → Set home here'
        return text

    def _fault_text(self, values):
        code = values.get('code', '?')
        j = self._joint_of(values)
        if code != p.HOME_FAILED or j is None:
            return f'Board fault: {code}. Clear it and home again.'
        reason = values.get('reason', '?')
        where = 'the first search' if values.get('pass', '0') == '0' else \
            f'touch {values.get("pass")}'
        why = {
            'no_stall': f'no stall in {where} (StallGuard baseline {values.get("base", "?")}: '
                        'lower drop, or check sgt and speed)',
            'spread': f'the touches spread {self._distance(j, values.get("spread", 0))}, more '
                      'than max_spread',
            'low_baseline': f'StallGuard read only {values.get("base", "?")} while moving freely '
                            f'in {where} (raise sgt, or it started against the stop)',
            'no_answer': 'a driver stopped answering',
            'diag_high': "the driver's DIAG pin read high before any stall (is its DIAG "
                         'jumper fitted?)',
            'no_gate': f'the gate never tripped in {where} (is it plugged in, its DIAG jumper '
                       'removed, and the tab passing through it? Check direction and search)',
            'gate_stuck': 'the gate never cleared: check gate_blocked_reads in the config '
                          '(ENDSTOPS with the slot open and blocked), that the gate is plugged '
                          'in, and flag_width',
            'gate_wide': 'the gate read blocked far wider than its tab: check gate_blocked_reads '
                         'in the config (ENDSTOPS with the slot open and blocked)',
        }.get(reason, reason)
        return (f'Homing {j.urdf_name} failed: {why}. Positions are lost: Clear fault, then '
                'home again.')

    # ----- commands (return (ok, message)) ----------------------------------

    def _command(self, *request):
        if not self.link:
            return False, 'Not connected to the board'
        try:
            reply = self.link.request(*request)
        except LinkError as e:
            self._disconnect(e)
            return False, str(e)
        if not reply.ok:
            return False, f'{request[0]} refused: {reply.code} {reply.message}'.strip()
        return True, 'OK'

    def enable(self, on):
        if on:
            ok, message = self.configure_drivers()
            if not ok:
                return ok, message
        return self._command('ENABLE' if on else 'DISABLE')

    def configure_drivers(self):
        """Send DRIVERS: write each driver's current and microsteps. The drivers forget them
        whenever motor power goes off, and an unconfigured TMC5160 doesn't move its motor, so
        this runs before every ENABLE. Boards with no drivers to set up (the fake board) don't
        know DRIVERS; that's fine. Drivers that don't answer are
        reported but don't block ENABLE, so a bench setup with some slots empty still works."""
        if not self.link:
            return False, 'Not connected to the board'
        try:
            reply = self.link.request('DRIVERS', timeout=DRIVERS_TIMEOUT)
        except LinkError as e:
            self._disconnect(e)
            return False, str(e)
        if reply.ok or reply.code == p.BAD_CMD:
            return True, 'OK'
        silent = [line.split()[1] for line in self.link.text
                  if line.startswith('DRIVER ') and len(line.split()) > 1
                  and not line.endswith(' ok')]
        self._say(f'Drivers not answering: {", ".join(silent) or reply.message or reply.code}'
                  ' (motor power off, wrong jumper, or empty slot?)')
        return True, 'OK'

    def home(self, joint, trace=False):
        """Home one joint (board or URDF name) by its arm.yaml `homing:` (D-38). The board
        replies at once; HOMED or FAULT follows. trace: the board sends an SG event per
        StallGuard reading (collected in sg_events)."""
        try:
            j = self.config.joint(joint)
        except KeyError as e:
            return False, str(e.args[0])
        if not self.link:
            return False, 'Not connected to the board'
        if j.name not in self.homeable:
            return False, (f'{j.urdf_name} has no homing: in the config' if j.homing is None
                           else f'This firmware cannot home {j.urdf_name} '
                                f'({j.homing.method} homing): flash the current firmware')
        if self.jog_enabled:
            return False, 'Turn Jog off first'
        if self.cycle is not None:
            return False, 'Home all is running'
        if self.run:
            return False, 'Wait for the arm to stop first'
        try:
            self._read_status()   # the last poll may predate Motors on
        except LinkError as e:
            self._disconnect(e)
            return False, str(e)
        if self.board.get('enabled') != '1':
            return False, 'Turn the motors on first'
        ok, message = self._command('HOME', j.name, *(['TRACE'] if trace else []))
        if ok:
            self._say(f'Homing {j.urdf_name}…')
        return ok, message

    # ----- the full homing cycle (arm.yaml home_sequence) ---------------------

    def home_all(self):
        """Run arm.yaml's home_sequence: HOME, move and turn the joints in its order (R home,
        R in to 0, Yaw home, Yaw turned 20 deg, Z home, Pitch home, R out to min). Replies at
        once; poll() runs it."""
        steps = self.config.home_sequence
        if not steps:
            return False, 'No home_sequence in the config'
        if not self.link:
            return False, 'Not connected to the board'
        if self.cycle is not None:
            return False, 'Already homing all'
        if self.jog_enabled:
            return False, 'Turn Jog off first'
        if self.run:
            return False, 'Wait for the arm to stop first'
        cannot = [self.config.joint(st.joint).urdf_name for st in steps
                  if st.kind == 'home' and st.joint not in self.homeable]
        if cannot:
            return False, (f'This firmware cannot home {", ".join(cannot)}: flash the current '
                           'firmware')
        try:
            self._read_status()
        except LinkError as e:
            self._disconnect(e)
            return False, str(e)
        if self.board.get('state') != p.IDLE:
            return False, f'The board is {self.board.get("state", "not reporting")}, not IDLE'
        if self.board.get('enabled') != '1':
            return False, 'Turn the motors on first'
        self.cycle = HomeCycle(list(steps))
        ok, message = self._cycle_start_step()
        if not ok:
            return False, message
        return True, 'OK'

    def _cycle_text(self, step):
        c = self.cycle
        j = self.config.joint(step.joint)
        what = (f'homing {j.urdf_name}' if step.kind == 'home' else
                f'turning {j.urdf_name} by {math.degrees(step.value):g} deg'
                if step.kind == 'turn' else
                f'moving {j.urdf_name} to {step.value * 1000:g} mm' if j.unit == 'm' else
                f'moving {j.urdf_name} to {math.degrees(step.value):g} deg')
        return f'Home all {c.k + 1}/{len(c.steps)}: {what}…'

    def _cycle_start_step(self):
        """Start steps[k], or finish. (ok, message); a failure ends the cycle."""
        c = self.cycle
        if c.k >= len(c.steps):
            return self._cycle_finish()
        step = c.steps[c.k]
        j = self.config.joint(step.joint)
        if step.kind == 'home':
            ok, message = self._command('HOME', j.name)
            if not ok:
                return self._cycle_fail(message)
            c.waiting = 'home'
            self._say(self._cycle_text(step))
            return True, 'OK'
        ok, message = self._cycle_move(j, step.value, relative=step.kind == 'turn')
        if not ok:
            return self._cycle_fail(message)
        c.waiting = 'move'
        self._say(self._cycle_text(step))
        return True, 'OK'

    def _cycle_move(self, j, value, relative=False):
        """Move one joint to `value`, the others held. Moves need every joint known: the
        ones not homed yet are declared where the board counts them (SETPOS of the same
        steps keeps the homed ones homed). Past a soft limit (toward the homing stop) the
        board's LIMITS are stretched until the cycle ends."""
        try:
            self._read_status()
        except LinkError as e:
            self._disconnect(e)
            return False, str(e)
        start = p.parse_positions(self.board['pos'])
        if self.board.get('homed') != '1':
            ok, message = self._command('SETPOS', *start)
            if not ok:
                return False, message
        i = self.config.names.index(j.name)
        # Plan with the limits stretched to the homing stop for this joint and for every one
        # the cycle has already stretched (R parked at 0 while Yaw turns).
        relaxed = copy.copy(self.config)
        relaxed.joints = list(self.config.joints)
        for k, jk in enumerate(self.config.joints):
            if k == i or jk.name in self.cycle.stretched:
                lo, hi = move_range(jk)
                relaxed.joints[k] = replace(jk, min=lo, max=hi)
        if relative:
            value += self.config.to_units(start)[i]
        if not j.min - 1e-9 <= value <= j.max + 1e-9 and j.name not in self.cycle.stretched:
            slo, shi = relaxed.joints[i].step_limits()
            ok, message = self._command('LIMITS', j.name, slo, shi, j.max_rate())
            if not ok:
                return False, message
            self.cycle.stretched.add(j.name)
        target = relaxed.to_units(start)
        target[i] = value
        try:
            segments, move, _ = plan_run(relaxed, start, [0.0], [target], 0.25)
        except PlanError as e:
            return False, str(e)
        for _, steps in segments:
            for k in range(len(steps)):
                if k != i:
                    steps[k] = start[k]
        if not segments:
            return True, 'Already there'
        self.run = Run(segments, move, done_message=f'{j.urdf_name} moved')
        self.progress = 0.0
        return True, 'OK'

    def _cycle_event(self, event):
        c = self.cycle
        step = c.steps[c.k]
        if event.name == p.EVENT_FAULT:
            self._cycle_fail(self.message, say=False)   # the fault's own text says why
        elif event.name == p.STOPPED:
            self._cycle_fail('Stopped')
        elif c.waiting == 'home' and event.name == p.HOMED \
                and event.values.get('joint') == step.joint:
            c.homed.append(self.config.joint(step.joint).urdf_name)
            self._cycle_next()
        elif c.waiting == 'move' and event.name == p.DONE:
            self._cycle_next()

    def _cycle_next(self):
        """On to the next step. A move that is already there sends no segments (no DONE
        comes), so go straight on past it."""
        c = self.cycle
        while self.cycle is c:
            c.k += 1
            c.waiting = None
            ok, _ = self._cycle_start_step()
            if not ok or self.cycle is not c or c.waiting == 'home' or self.run is not None:
                return

    def _cycle_finish(self):
        c = self.cycle
        self.cycle = None
        self._limits_to_restore |= c.stretched
        self._restore_limits()
        homing = {st.joint for st in c.steps if st.kind == 'home'}
        others = [j.urdf_name for j in self.config.joints if j.name not in homing]
        text = f'Home all done: homed {", ".join(c.homed)}.'
        if others:
            text += (f' Not homed by the cycle: {", ".join(others)} (they keep the position '
                     'the board had; Home ▾ or Set home here)')
        self._say(text)
        return True, 'OK'

    def _cycle_fail(self, message, say=True):
        c = self.cycle
        self.cycle = None
        if c is not None:
            self._limits_to_restore |= c.stretched
            self._restore_limits()
        if say:
            step = c.steps[c.k] if c is not None and c.k < len(c.steps) else None
            where = f' at step {c.k + 1} ({step})' if step is not None else ''
            self._say(f'Home all stopped{where}: {message}')
        return False, message

    def _restore_limits(self):
        """Put stretched LIMITS back (the board takes LIMITS only while not moving)."""
        if (not self._limits_to_restore or not self.link or self.run is not None
                or self.jog is not None):
            return
        if self.board.get('state') not in (p.IDLE, p.FAULT):
            return
        for name in sorted(self._limits_to_restore):
            j = self.config.joint(name)
            lo, hi = j.step_limits()
            ok, _ = self._command('LIMITS', name, lo, hi, j.max_rate())
            if ok:
                self._limits_to_restore.discard(name)

    def assume_homed(self):
        """Tell the board the arm is sitting at its home position, for the joints that have
        no homing yet. Joints that HOME found (STATUS found=) keep the position it gave them."""
        if not self.link:
            return False, 'Not connected to the board'
        try:
            self._read_status()
        except LinkError as e:
            self._disconnect(e)
            return False, str(e)
        steps = [0] * len(p.JOINTS)
        found = self.board.get('found', '').split(',')
        kept = []
        if len(found) == len(p.JOINTS):
            pos = p.parse_positions(self.board['pos'])
            for i, f in enumerate(found):
                if f == '1':
                    steps[i] = pos[i]
                    kept.append(self.config.joints[i].urdf_name)
        ok, message = self._command('SETPOS', *steps)
        if ok:
            self._say('Told the board the arm is at home'
                      + (f' (kept {", ".join(kept)} where homing put them)' if kept else ''))
        return ok, message

    def clear(self):
        return self._command('CLEAR')

    def stop(self):
        was_running = self.run is not None or self.jog is not None
        self.run = None
        if self.jog:
            self.jog = None
            self._jog_need_rest = True   # don't start again while the stick is still held
        ok, message = self._command('STOP')
        if ok and was_running:
            self._say('Stopped')
        return ok, message

    def start_run(self, times, positions):
        """Run a path (times in s, positions in board order and joint units)."""
        ok, message = self._check_can_move()
        if not ok:
            return ok, message
        start = p.parse_positions(self.board['pos'])
        try:
            segments, move, path = plan_run(self.config, start, times, positions)
        except PlanError as e:
            self._say(f'Cannot run: {e}')
            return False, str(e)
        self.run = Run(segments, move + path)
        self.progress = 0.0
        self._say(f'Running: {move:.1f} s to the start, then {path:.1f} s of path')
        return True, 'OK'

    def go_to_start(self, times, positions):
        """Move to a path's first point (board order, joint units) and stop there: the same
        move Run does before the path. Only the first point is checked (a path too fast at
        this playback speed can still be gone to, then run slower)."""
        ok, message = self._check_can_move()
        if not ok:
            return ok, message
        start = p.parse_positions(self.board['pos'])
        try:
            segments, move, _ = plan_run(self.config, start, times[:1], positions[:1])
        except PlanError as e:
            self._say(f'Cannot go to the start: {e}')
            return False, str(e)
        self.run = Run(segments, move, done_message="At the path's start")
        self.progress = 0.0
        self._say(f"Moving to the path's start ({move:.1f} s)")
        return True, 'OK'

    def move_joint(self, joint, value, relative=False, speed_scale=0.25):
        """Manual jogging: move one joint (board index) to `value`, or by `value` if
        relative, in joint units, at speed_scale of its speed and acceleration limits."""
        if not 0 < speed_scale <= 1:
            return False, 'speed_scale must be in (0, 1]'
        ok, message = self._check_can_move()
        if not ok:
            return ok, message
        start = p.parse_positions(self.board['pos'])
        target = self.config.to_units(start)
        j = self.config.joints[joint]
        target[joint] = target[joint] + value if relative else value
        if not j.min - 1e-9 <= target[joint] <= j.max + 1e-9:
            return False, (f'{j.urdf_name} to {target[joint]:.4f} {j.unit} is outside its '
                           f'limits [{j.min}, {j.max}]')
        # The other joints stay exactly where they are, not at a rounded copy.
        try:
            segments, move, _ = plan_run(self.config, start, [0.0], [target], speed_scale)
        except PlanError as e:
            return False, str(e)
        for _, steps in segments:
            for k in range(len(steps)):
                if k != joint:
                    steps[k] = start[k]
        self.run = Run(segments, move, done_message=f'{j.urdf_name} moved')
        self.progress = 0.0
        self._say(f'Moving {j.urdf_name} ({move:.1f} s)')
        return True, 'OK'

    def run_segments(self, segments, duration, start_message='Moving', done_message='Finished'):
        """Run segments built elsewhere (dur_us, steps in board order), e.g. arm_bench's
        speed and acceleration tests. The board still checks them against its LIMITS."""
        ok, message = self._check_can_move()
        if not ok:
            return ok, message
        if not segments:
            return False, 'Nothing to move'
        self.run = Run(list(segments), duration, done_message=done_message)
        self.progress = 0.0
        self._say(start_message)
        return True, 'OK'

    def _check_can_move(self):
        if not self.link:
            return False, 'Not connected to the board'
        if self.cycle is not None:
            return False, 'Home all is running'
        if self.jog_enabled:
            return False, 'Turn Jog off first'
        if self.run:
            return False, 'Already moving'
        try:
            self._read_status()   # the last poll may predate a command just sent
        except LinkError as e:
            self._disconnect(e)
            return False, str(e)
        b = self.board
        if b.get('state') != p.IDLE:
            return False, f'The board is {b.get("state", "not reporting")}, not IDLE'
        if b.get('enabled') != '1':
            return False, 'Enable the motors first'
        if b.get('homed') != '1':
            return False, 'Home the arm first'
        return True, 'OK'

    # ----- live jogging (docs/controller_jog_plan.md) -----------------------

    @property
    def jog_available(self):
        return self._jogger is not None

    def set_jog_request(self, values):
        """The latest jog request: 6 values, -1..1 (vx, vy, vz, pan, tilt, focus). Safe to
        call from another thread: it only replaces one tuple."""
        self._jog_request = (tuple(float(v) for v in values), self._clock())

    def _current_request(self):
        values, received = self._jog_request
        if not self.jog_enabled or self._clock() - received > self.jog_timeout:
            return (0.0,) * 6
        return values

    def set_jog_enabled(self, on):
        """Jog on: /arm/jog requests move the arm. Off: a jog in progress ramps to a stop."""
        if not on:
            if self.jog_enabled:
                self.jog_enabled = False
                self._say('Jog off')
            return True, 'OK'
        if not self._jogger:
            return False, 'Jogging is unavailable (arm_bridge could not load the arm geometry)'
        if self.cycle is not None:
            return False, 'Home all is running'
        if not self.link:
            return False, 'Not connected to the board'
        if self.run:
            return False, 'Wait for the arm to stop first'
        self.jog_enabled = True
        self._jog_need_rest = True
        self._say('Jog on')
        return True, 'OK'

    def _jog_depth(self):
        """Segments to keep queued (not counting the one playing)."""
        return max(2, round(self.jog_lookahead * 1e6 / JOG_SEGMENT_US))

    def _jog_poll(self):
        """Called every poll after STATUS: start, feed or finish a jog."""
        request = self._current_request()
        idle_request = not any(request)
        if idle_request:
            self._jog_need_rest = False
        jog = self.jog
        if jog is None:
            if idle_request or self._jog_need_rest or self.run or not self.jog_enabled:
                return
            b = self.board
            if b.get('state') != p.IDLE or b.get('enabled') != '1' or b.get('homed') != '1':
                return
            pos = p.parse_positions(b['pos'])
            self._jogger.start(self.config.to_units(pos))
            if not self._stretch_for_jog(pos):
                self._jog_need_rest = True
                return
            jog = self.jog = Jog(self._jogger)
            self.message = 'Jogging'
        if jog.end_sent:
            return
        queued = self._queue_size - self.link.free
        if jog.go_sent:
            jog.lowest_queue = queued if jog.lowest_queue is None else min(jog.lowest_queue,
                                                                            queued)
        depth = self._jog_depth()
        sent_now = 0
        while queued < depth and sent_now < MAX_SEGS_PER_POLL:
            q = jog.jogger.step(request)
            reply = self.link.request('SEG', JOG_SEGMENT_US, *self.config.to_steps(q))
            if not reply.ok:
                self.link.request('STOP')
                self.jog = None
                self._jog_need_rest = True
                self._say(f'Jog stopped: the board refused a segment: '
                          f'{reply.code} {reply.message}'.strip())
                return
            jog.sent += 1
            sent_now += 1
            queued = self._queue_size - self.link.free
        if not jog.go_sent:
            self.link.check('GO')
            jog.go_sent = True
        if idle_request and not jog.jogger.moving:
            self.link.check('END')
            jog.end_sent = True

    def _stretch_for_jog(self, pos):
        """A joint outside its limits (R parked at 0 by a stopped Home all, a limit tightened
        in arm.yaml): stretch the board's LIMITS to where it is, so the jog can bring it back
        in (the jogger moves it only inward). Put back once the jog is over."""
        for i in self._jogger.outside_limits():
            j = self.config.joints[i]
            lo, hi = j.step_limits()
            lo, hi = min(lo, pos[i]), max(hi, pos[i])
            ok, message = self._command('LIMITS', j.name, lo, hi, j.max_rate())
            if not ok:
                self._say(f'Jog: {j.urdf_name} is outside its limits and the board would not '
                          f'stretch them: {message}')
                return False
            self._limits_to_restore.add(j.name)
            unit = j.unit
            where = self.config.to_units(pos)[i]
            self._say(f'{j.urdf_name} is at {where:.4g} {unit}, outside its limits '
                      f'[{j.min:g}, {j.max:g}]: it can only jog back toward them')
        return True

    def _on_jog_event(self, event):
        jog = self.jog
        self.jog = None
        if event.name == p.DONE:
            if jog.lowest_queue == 0:
                self.log(f'Jog: the queue nearly ran dry ({jog.sent} segments); '
                         'consider a longer jog_lookahead')
            self.message = 'Jog on' if self.jog_enabled else 'Jog off'
            return
        if event.name not in (p.UNDERRUN, p.WATCHDOG, p.STOPPED, p.EVENT_FAULT):
            self.jog = jog   # not about motion: keep going
            return
        self._jog_need_rest = True   # don't start again while the stick is still held
        if event.name == p.UNDERRUN:
            self.jog_underruns += 1
            self._say(f'Jog stopped: the PC fell behind (queue ran empty, '
                      f'{self.jog_underruns} so far). Raise jog_lookahead if it keeps happening.')
        elif event.name == p.WATCHDOG:
            self._say('Jog stopped: the board stopped hearing from the PC')
        elif event.name == p.STOPPED:
            self._say('Stopped')
        else:
            self._say(self._fault_text(event.values))


def _caps(values):
    """The board's caps from a HELLO reply, as ints. LinkError if any is missing."""
    missing = [key for key in p.CAPS if key not in values]
    if missing:
        raise LinkError(f'board HELLO is missing {", ".join(missing)}')
    return {key: int(values[key]) for key in p.CAPS}
