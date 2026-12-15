"""Calibration: each joint's origin, range and steps per unit, measured on the arm (the
Speed / accel tab's "Calibrate" box, calibrate_panel.py).

Origin first, then range, for every joint. The origin is the pose the arm starts in in RViz
(every joint at 0). Per joint:

  THETA, YAW (continuous, optical gate): Home to the gate, then turn on the same way until
      the gate trips again, then a turn back (unwinds the cables), twice: steps per trip = one
      turn (steps_per_unit). Jog to
      the origin, Set origin here: gate_at. No limits.
  PITCH (stall camera-back into its camera-up stop; or an optical gate): Home, jog to level, Mark
      level (0): the origin, stop_at (gate_at). Jog to straight down, Mark the second angle
      (-90 deg, editable): steps_per_unit. A stall also gives the backoff that ends homing on
      arm.yaml's limit on the stop's side (stop_limit); the limits stay as arm.yaml has them.
  Z (homes UP into its top stop): drive down into the base (stall), jog up to the origin
      (the belt just tensioned, the arm just lifting), Set origin here. Find the top (HOME):
      stop_at, then it drives back to the origin to check; jog and Set origin here again to
      adjust. Limits 5 mm inside the top; min = the origin (see Z_MIN_*). Measured travel
      origin -> top (tape measure, optional): steps_per_unit.
  R, FOCUS (the stall is the origin, exactly 0): Home, then drive to the far hard stop.
      R: limits 5 mm inside each stop, steps_per_unit from a measured stop -> stop travel
      (optional). FOCUS: steps_per_unit from the lens throw (lens.yaml throw_deg); its
      limits come from the lens.

Nothing here writes arm.yaml: snippet() gives the measured keys as YAML to paste over the
ones in arm.yaml, and check() runs them through arm_config first.

All marks are board steps in the board's current count. A HOME re-references the count (the
stop or gate becomes stop_pos), and so does Set origin here (the origin becomes step 0):
every mark is shifted with it (JointCal.shift), so they stay at the same physical places.
"""

import copy
import math
import os
import time
from dataclasses import dataclass, field

import yaml

import arm_config
from arm_bridge import protocol as p

MARGIN_M = 0.005          # limits sit 5 mm inside each hard stop (Z, R)
TURNS = 2                 # full turns measured, each followed by a turn back (THETA, YAW)
TURN_MARGIN = 0.15        # each turn is driven this much short, then HOME finds the gate
SECOND_ANGLE_DEG = -90.0  # PITCH's second mark: straight down
SCAN_FACTOR = 1.25        # a drive to a hard stop goes at most search x this
JOG_ORIGIN = ('Z',)       # stall joints whose origin is jogged to (the rest: stall = origin)
FULL_TURN = ('THETA', 'YAW')   # gate joints that turn all the way round (PITCH can't:
                               # arm.yaml calls it continuous only for now)
MARK_JOINTS = ('PITCH',)       # origin = level, marked by hand, whichever way it homes

# Z's min. The bottom stall is past the point where the carriage meets the base by the belt
# slack, so it can't be trusted for a limit; the origin (just lifting off) is the lowest safe
# place. DEFAULT, confirm with user: min = the origin (a). Option b, min = origin + 5 mm,
# leaves home (0, the RViz start pose) outside the limits.
Z_MIN_ORIGIN = 'origin'
Z_MIN_ABOVE = 'origin + 5 mm'
Z_MIN_DEFAULT = Z_MIN_ORIGIN   # DEFAULT, confirm with user


def kind(joint):
    """How a joint is calibrated: 'turn', 'marks', 'jog' (Z), 'stall' (R), 'focus', or None
    (no homing: nothing to calibrate here)."""
    h = joint.homing
    if h is None:
        return None
    if joint.name in MARK_JOINTS:
        return 'marks'
    if h.method == 'gate':
        return 'turn' if joint.name in FULL_TURN else 'marks'
    if joint.name in JOG_ORIGIN:
        return 'jog'
    return 'focus' if joint.kind == 'focus' else 'stall'


def board_dir(joint):
    """+1/-1: the homing direction in board steps."""
    return joint.homing.direction * (1 if joint.steps_per_unit > 0 else -1)


@dataclass
class JointCal:
    """One joint's marks, in board steps (the board's current count)."""
    origin: int = None        # the RViz start pose (value 0)
    gate: int = None          # where the gate trips, approached in the homing direction
    stop: int = None          # the homing hard stop (stall joints), where HOME put it
    far: int = None           # the hard stop the other way (Z: the base; R, FOCUS: far end)
    second: int = None        # PITCH: the second mark
    second_angle: float = math.radians(SECOND_ANGLE_DEG)
    turns: list = field(default_factory=list)   # steps per full turn, each measured
    measured: float = None    # tape measure, m (Z: origin -> top; R: stop -> stop)
    z_min: str = Z_MIN_DEFAULT

    MARKS = ('origin', 'gate', 'stop', 'far', 'second')

    def shift(self, delta):
        """The board's count moved by `delta` (HOME, SETPOS): move every mark with it."""
        for name in self.MARKS:
            value = getattr(self, name)
            if value is not None:
                setattr(self, name, value + delta)


def median(values):
    """The firmware's median: the middle of the sorted values (the upper one of two)."""
    ordered = sorted(values)
    return ordered[len(ordered) // 2]


def home_trip(run, stop_pos):
    """Where a HOME TRACE found its stop or gate, in the count from before the HOME.

    The first search's TOUCH is in that count; there the board calls the trip stop_pos, and
    the touches after it are in the new count, whose median then becomes stop_pos again."""
    first = run.passes.get(0)
    if first is None or first.touch is None:
        raise ValueError('the HOME trace has no first touch')
    touches = [run.passes[n].touch for n in sorted(run.passes)
               if n >= 1 and run.passes[n].touch is not None]
    if not touches:
        return first.touch
    return median(touches) - stop_pos + first.touch


def wrap(angle):
    """To (-pi, pi]."""
    a = math.fmod(angle + math.pi, 2 * math.pi)
    if a <= 0:
        a += 2 * math.pi
    return a - math.pi


@dataclass
class Result:
    values: dict = field(default_factory=dict)    # arm.yaml key path (tuple) -> value
    notes: dict = field(default_factory=dict)     # key path -> comment
    todo: list = field(default_factory=list)      # what is still to measure
    warnings: list = field(default_factory=list)


def compute(joint, cal, lens=None):
    """The arm.yaml values the marks give. `joint` is arm_config's (arm.yaml as written)."""
    r = Result()
    k = kind(joint)
    if k is None:
        r.todo.append(f'{joint.name} has no homing: block, so nothing to calibrate here')
        return r
    h = joint.homing
    old = joint.steps_per_unit
    new = None
    linear = joint.unit == 'm'

    if k == 'turn':
        if cal.turns:
            mean = sum(cal.turns) / len(cal.turns)
            new = math.copysign(mean / (2 * math.pi), old)
            spread = max(cal.turns) - min(cal.turns)
            r.notes[('steps_per_unit',)] = (f'{len(cal.turns)} turns of {round(mean)} steps, '
                                            f'spread {spread}')
        else:
            r.todo.append('Measure full turns')
    elif k == 'marks':
        if cal.origin is not None and cal.second is not None and cal.second != cal.origin:
            new = (cal.second - cal.origin) / cal.second_angle
            r.notes[('steps_per_unit',)] = (f'level to {math.degrees(cal.second_angle):g} '
                                            f'deg: {cal.second - cal.origin} steps')
        else:
            r.todo.append('Mark the second angle (straight down)')
    elif k == 'jog':
        if cal.measured and cal.stop is not None and cal.origin is not None:
            new = (cal.stop - cal.origin) / (h.direction * cal.measured)
            r.notes[('steps_per_unit',)] = (f'{cal.stop - cal.origin} steps over a measured '
                                            f'{cal.measured * 1000:g} mm (origin to top)')
    elif k == 'stall':
        if cal.measured and cal.far is not None and cal.origin is not None:
            new = (cal.far - cal.origin) / (-h.direction * cal.measured)
            r.notes[('steps_per_unit',)] = (f'{cal.far - cal.origin} steps over a measured '
                                            f'{cal.measured * 1000:g} mm (stop to stop)')
    elif k == 'focus':
        throw = math.radians(float((lens or {}).get('throw_deg', 0)))
        if not throw:
            r.warnings.append('The lens file has no throw_deg: no steps_per_unit for FOCUS')
        elif cal.far is not None and cal.origin is not None:
            new = (cal.far - cal.origin) / (-h.direction * throw)
            r.notes[('steps_per_unit',)] = (f'{cal.far - cal.origin} steps over the lens\'s '
                                            f'{math.degrees(throw):g} deg throw')
    if new is not None:
        if (new > 0) != (old > 0):
            r.warnings.append(f'The measured steps_per_unit ({new:.4g}) has the opposite sign '
                              f'to arm.yaml\'s ({old:.4g}): did the joint move the wrong way '
                              '(invert_dir)? Not used.')
            new = None
        else:
            change = (abs(new) / abs(old) - 1) * 100
            r.values[('steps_per_unit',)] = round(new, 4)
            r.notes[('steps_per_unit',)] += f'; {change:+.2f}% vs now ({old:.4f})'
    spu = new or old

    def value(steps):
        return (steps - cal.origin) / spu

    if cal.origin is None:
        r.todo.insert(0, 'Home' if k in ('stall', 'focus') else 'Set origin here')
        return r

    if k == 'marks' and h.method != 'gate':
        if cal.stop is None:
            r.todo.insert(0, 'Home')
        else:
            stop_at = value(cal.stop)
            r.values[('homing', 'stop_at')] = round(stop_at, 5)
            r.notes[('homing', 'stop_at')] = (f'{math.degrees(stop_at):.2f} deg from the '
                                              'origin')
            stop_limit(joint, stop_at, r)
    elif k in ('turn', 'marks'):
        if cal.gate is None:
            r.todo.insert(0, 'Home to the gate')
        else:
            gate_at = value(cal.gate)
            if k == 'turn':
                gate_at = wrap(gate_at)
            r.values[('homing', 'gate_at')] = round(gate_at, 5)
            r.notes[('homing', 'gate_at')] = (f'{math.degrees(gate_at):.2f} deg from the '
                                              'origin')
    elif k == 'jog':
        if cal.stop is None:
            r.todo.append('Find the top (HOME)')
        else:
            stop_at = value(cal.stop)
            r.values[('homing', 'stop_at')] = round(stop_at, 5)
            r.notes[('homing', 'stop_at')] = f'the top stop, {stop_at * 1000:.1f} mm above the origin'
            inside = stop_at - h.direction * MARGIN_M
            low = 0.0 if cal.z_min == Z_MIN_ORIGIN else h.direction * MARGIN_M
            lo, hi = sorted((low, inside))
            r.values[('min',)] = round(lo, 5)
            r.values[('max',)] = round(hi, 5)
            r.notes[('max' if h.direction > 0 else 'min',)] = '5 mm inside the top stop'
            r.notes[('min' if h.direction > 0 else 'max',)] = (
                'the origin (DEFAULT, confirm with user)' if cal.z_min == Z_MIN_ORIGIN
                else '5 mm above the origin')
            if cal.z_min != Z_MIN_ORIGIN:
                r.warnings.append('Z min = origin + 5 mm leaves home (0, the RViz start pose) '
                                  'outside the limits: the arm can\'t go back to it.')
        if cal.far is not None:
            below = -value(cal.far) * h.direction * 1000
            r.notes[('note',)] = (f'the bottom stall was {below:.1f} mm below the origin '
                                  '(contact + belt slack)')
    elif k == 'stall':
        r.values[('homing', 'stop_at')] = 0.0
        r.notes[('homing', 'stop_at')] = 'the stall is the origin'
        if cal.far is None:
            r.todo.append('Find the far stop')
        else:
            far = value(cal.far)
            near_limit = h.direction * -MARGIN_M
            far_limit = far + h.direction * MARGIN_M
            lo, hi = sorted((near_limit, far_limit))
            r.values[('min',)] = round(lo, 5)
            r.values[('max',)] = round(hi, 5)
            r.notes[('min',)] = r.notes[('max',)] = '5 mm inside the hard stop'
            if not lo <= joint.home <= hi:
                r.warnings.append(
                    f'home ({joint.home:g}, the RViz start pose) is outside these limits: the '
                    'stall end is the origin, and the limit sits 5 mm inside it. arm_config '
                    'accepts it (homing ends at stop_at - direction x backoff, inside), but '
                    'nothing can move the joint back to 0. DEFAULT, confirm with user.')
    elif k == 'focus':
        if cal.far is None:
            r.todo.append('Find the far stop')
        else:
            span = (cal.far - cal.origin) / spu
            r.notes[('note',)] = f'stop to stop {math.degrees(span):.1f} deg of ring'
    if linear and k in ('jog', 'stall') and not cal.measured:
        r.todo.append('Measured travel (optional): steps_per_unit')
    return r


def offset_key(joint):
    """The homing: key that says where the stop or gate is, measured from the origin:
    gate_at (gate joints) or stop_at (stall joints)."""
    return 'gate_at' if joint.homing.method == 'gate' else 'stop_at'


def origin_offset(joint, reading):
    """The Home & offset tab's math. After HOME the board counts the stop/gate as arm.yaml's
    stop_at/gate_at; jogged to the true origin, the board reads `reading` (joint units, from
    the count since that HOME). The origin is really 0, so everything the board reads is
    `reading` too high: the stop/gate is really at stop_at - reading. Continuous joints are
    wrapped to (-pi, pi]."""
    offset = joint.homing.stop_at - reading
    return wrap(offset) if joint.continuous else offset


def offset_result(joint, offset):
    """origin_offset() as a Result, for snippet() and check()."""
    key = offset_key(joint)
    r = Result()
    r.values[('homing', key)] = round(offset, 5)
    what = 'the gate' if key == 'gate_at' else 'the stop'
    if joint.unit == 'm':
        r.notes[('homing', key)] = f'{what} is {offset * 1000:.1f} mm from the origin'
    else:
        r.notes[('homing', key)] = f'{what} is {math.degrees(offset):.2f} deg from the origin'
    if kind(joint) == 'marks' and key == 'stop_at':
        stop_limit(joint, offset, r)
    return r


def stop_limit(joint, stop_at, r):
    """PITCH homing by stall: arm_config wants the limit on the stop's side between where
    homing ends (stop_at - direction x backoff) and the stop. Keep arm.yaml's limit (it is
    chosen to stay clear of the stop, e.g. Pitch max 45 deg up) and set backoff so homing
    ends on it; only if the new stop is not past that limit, move the limit to where homing
    ends with the current backoff. Into Result `r`."""
    h = joint.homing
    side = 'max' if h.direction > 0 else 'min'
    limit = joint.limit_max if h.direction > 0 else joint.limit_min
    backoff = h.direction * (stop_at - limit)
    if backoff > 1e-9:
        r.values[('homing', 'backoff')] = round(backoff, 5)
        r.notes[('homing', 'backoff')] = f'homing ends on {side} ({_fmt(limit)}), arm.yaml\'s limit'
    else:
        r.values[(side,)] = round(stop_at - h.direction * h.backoff, 5)
        r.notes[(side,)] = 'where homing ends, backoff inside the stop'


def _fmt(v):
    # 5 decimals: 0.01 mm, 0.0006 deg (the values are rounded to that).
    return f'{v:.5f}' if isinstance(v, float) else str(v)


def snippet(joint, result, when=None):
    """The measured keys as YAML, indented as in arm.yaml's joints: section."""
    if not result.values:
        return ''
    when = when or time.strftime('%Y-%m-%d %H:%M')
    lines = [f'  {joint.name}:    # arm_bench calibration {when}: paste over these keys']
    top = [path for path in result.values if len(path) == 1]
    homing = [path for path in result.values if path[0] == 'homing']

    def line(indent, path):
        text = f'{" " * indent}{path[-1]}: {_fmt(result.values[path])}'
        note = result.notes.get(path)
        return f'{text:<38} # {note}' if note else text
    for key in ('steps_per_unit', 'min', 'max'):
        if (key,) in top:
            lines.append(line(4, (key,)))
    if homing:
        lines.append('    homing:')
        for path in homing:
            lines.append(line(6, path))
    if ('note',) in result.notes:
        lines.append(f'    # {result.notes[("note",)]}')
    return '\n'.join(lines) + '\n'


def merged(data, joint_name, values):
    """arm.yaml's data with `values` (key path -> value) put into joint `joint_name`."""
    data = copy.deepcopy(data)
    raw = data['joints'][joint_name]
    for path, v in values.items():
        node = raw
        for key in path[:-1]:
            node = node.setdefault(key, {})
        node[path[-1]] = v
    return data


def check(config_path, joint_name, values):
    """None if arm.yaml with these values passes arm_config's checks, else why not."""
    if not values:
        return None
    with open(config_path) as f:
        data = yaml.safe_load(f)
    try:
        arm_config.parse(merged(data, joint_name, values),
                         os.path.dirname(os.path.abspath(config_path)), config_path)
    except arm_config.ConfigError as e:
        return str(e)
    return None


class Calibrator:
    """Runs the calibration's moves on a Bench, one queued action at a time. tick() from the
    window's timer. Each action returns (ok, message) and may set self.wait, a function that
    returns None while waiting, then True (go on) or False (stop: self.message says why)."""

    def __init__(self, bench):
        self.bench = bench
        self.cals = {}
        self.actions = []
        self.wait = None
        self.message = ''
        self.measuring = None     # joint index while full turns are measured
        self.unwound = 0          # steps the last unwind moved (counted back into the turn)

    def cal(self, joint_index):
        return self.cals.setdefault(joint_index, JointCal())

    def joint(self, joint_index):
        return self.bench.arm_config.joints[joint_index]

    @property
    def busy(self):
        return self.wait is not None or bool(self.actions)

    def _say(self, message):
        self.message = message
        self.bench.log(f'Calibrate: {message}')

    def cancel(self):
        self.actions = []
        self.wait = None
        self.measuring = None

    def tick(self):
        if self.wait is None:
            return
        done = self.wait()
        if done is None:
            return
        self.wait = None
        if done:
            self._next()
        else:
            self.cancel()

    def _run(self, *actions):
        if self.busy:
            return False, 'Calibration is busy'
        if self.bench.moving:
            return False, 'Not while moving'
        self.actions = list(actions)
        return self._next()

    def _next(self):
        while self.actions and self.wait is None:
            ok, message = self.actions.pop(0)()
            if message:
                self._say(message)
            if not ok:
                self.cancel()
                return False, message
        if not self.busy:
            self.measuring = None
        return True, self.message

    # ----- board actions ---------------------------------------------------------------

    def _declare(self, joint_index, steps=None):
        """SETPOS: the board counts this joint as `steps` (default: where it is) and knows
        every joint. Shifts the marks with the count."""
        b = self.bench
        try:
            b.bridge._read_status()
        except Exception as e:   # noqa: BLE001 - LinkError, or not connected
            return False, f'No status: {e}'
        now = b.steps
        if now is None:
            return False, 'Not connected'
        steps = now[joint_index] if steps is None else int(steps)
        delta = steps - now[joint_index]
        now[joint_index] = steps
        reply = b._request('SETPOS', *now)
        if reply is None or not reply.ok:
            return False, 'SETPOS refused' if reply else 'No connection'
        b.stale.discard(joint_index)
        self.cal(joint_index).shift(delta)
        b.bridge._read_status()
        return True, ''

    def _home(self, joint_index, turn=False):
        def start():
            ok, message = self.bench.home_trace(joint_index)
            if not ok:
                return False, message
            run = self.bench.tune_run
            self.wait = lambda: self._home_done(joint_index, run, turn)
            return True, f'Homing {self.joint(joint_index).name}'
        return start

    def _home_done(self, joint_index, run, turn):
        if not run.finished:
            return None
        j = self.bench.config.joints[joint_index]
        if run.result.name != p.HOMED:
            self._say(f'Homing failed: {self.bench.bridge.message}')
            return False
        stop_pos = j.to_steps(j.homing.stop_at)
        try:
            trip = home_trip(run, stop_pos)
        except ValueError as e:
            self._say(str(e))
            return False
        cal = self.cal(joint_index)
        before = cal.gate
        cal.shift(stop_pos - trip)
        k = kind(j)
        if k == 'marks' and j.homing.method != 'gate':
            cal.stop = stop_pos
        elif k in ('turn', 'marks'):
            if turn and before is not None:
                # The unwind turned back a turn between the two trips: add it back in.
                cal.turns.append(abs(trip - before - self.unwound))
                self.unwound = 0
                self._say(f'{j.name}: one turn = {cal.turns[-1]} steps')
            cal.gate = stop_pos
        else:
            cal.stop = stop_pos
            if k in ('stall', 'focus'):
                cal.origin = stop_pos    # the stall is the origin
        ok, message = self._declare(joint_index)
        if not ok:
            self._say(message)
            return False
        if k in ('stall', 'focus'):
            # Count from the origin: it becomes step 0 (to_steps(0)).
            now = self.bench.steps[joint_index]
            ok, message = self._declare(joint_index, now + j.to_steps(0.0) - cal.origin)
            if not ok:
                self._say(message)
                return False
        return True

    def _scan_far(self, joint_index):
        """Drive away from the homing stop (SGSCAN, stop at the stall) into the far stop."""
        def start():
            j = self.bench.config.joints[joint_index]
            h = j.homing
            steps = -board_dir(j) * math.ceil(h.search * SCAN_FACTOR * abs(j.steps_per_unit))
            ok, message = self.bench.sg_scan(joint_index, steps, stop=True)
            if not ok:
                return False, message
            run = self.bench.tune_run
            self.wait = lambda: self._scan_done(joint_index, run)
            return True, f'Driving {j.name} to its far stop'
        return start

    def _scan_done(self, joint_index, run):
        if not run.finished:
            return None
        result = run.result
        if result.name != p.SCANNED:
            self._say(f'The drive stopped: {self.bench.bridge.message}')
            return False
        if result.values.get('hard') != '1':
            self._say(f'It went {result.values.get("moved")} steps without stalling: no stop '
                      'found (check sgt, or the direction)')
            ok, _ = self._declare(joint_index)
            return False
        pos = int(float(result.values['pos']))
        self.cal(joint_index).far = pos
        ok, message = self._declare(joint_index, pos)
        if not ok:
            self._say(message)
            return False
        return True

    def _move(self, joint_index, target):
        """target: steps, or a function giving them when the move starts."""
        def start():
            t = target() if callable(target) else target
            if t is None:
                return False, 'Nowhere to go: that mark is not set'
            speed, accel = self.bench.jog_defaults(joint_index)
            ok, message = self.bench.move_to(joint_index, int(round(t)), speed, accel)
            if not ok and message == 'Already there':
                return True, ''
            if ok:
                self.wait = self._moved
            return ok, message
        return start

    def _moved(self):
        b = self.bench
        if b.moving:
            return None
        if b.board.get('state') == p.FAULT:
            self._say(f'Move failed: {b.bridge.message}')
            return False
        return True

    # ----- what the buttons do ----------------------------------------------------------

    def home(self, joint_index):
        return self._run(self._home(joint_index))

    def find_top(self, joint_index):
        """Z: HOME into the top stop, then back down to the origin to check it."""
        cal = self.cal(joint_index)
        if cal.origin is None:
            return False, 'Set the origin first'
        return self._run(self._home(joint_index),
                         self._move(joint_index, lambda: self.cal(joint_index).origin))

    def find_far(self, joint_index):
        """Z: into the base. R, FOCUS: into the far stop, then back to the homing end."""
        k = kind(self.joint(joint_index))
        if k in ('stall', 'focus'):
            if self.cal(joint_index).origin is None:
                return False, 'Home first (the stall is the origin)'
            j = self.bench.config.joints[joint_index]
            end = j.to_steps(j.homing.end)
            return self._run(self._scan_far(joint_index), self._move(joint_index, end))
        return self._run(self._scan_far(joint_index))

    def _unwind(self, joint_index, per_turn, step):
        """Turn back one turn (against the homing direction), so the cables never wind up
        more than one turn; the steps moved are added back into the next turn measured."""
        def target():
            now = self.bench.steps[joint_index]
            back = -step * per_turn
            self.unwound = int(round(back))
            return now + self.unwound
        return self._move(joint_index, target)

    def measure_turns(self, joint_index, turns=TURNS):
        """THETA, YAW: home, then `turns` times: nearly a turn on (clockwise), HOME again
        (the turn is measured), then a turn back (counterclockwise) to unwind the cables."""
        j = self.bench.config.joints[joint_index]
        cal = self.cal(joint_index)
        cal.turns = []
        self.unwound = 0
        actions = [] if cal.gate is not None else [self._home(joint_index)]
        per_turn = 2 * math.pi * abs(j.steps_per_unit)
        step = board_dir(j)

        def ahead():
            now = self.bench.steps[joint_index]
            return now + step * (1 - TURN_MARGIN) * per_turn
        for _ in range(turns):
            actions += [self._move(joint_index, ahead), self._home(joint_index, turn=True),
                        self._unwind(joint_index, per_turn, step)]
        self.measuring = joint_index
        return self._run(*actions)

    def set_origin(self, joint_index):
        """This position is the origin: the board counts it as to_steps(0)."""
        if self.busy or self.bench.moving:
            return False, 'Not while moving'
        if not self.bench.position_known(joint_index):
            return False, 'The position is unknown: home (or drive to a stop) first'
        j = self.bench.config.joints[joint_index]
        ok, message = self._declare(joint_index, j.to_steps(0.0))
        if ok:
            self.cal(joint_index).origin = j.to_steps(0.0)
            message = f'{j.name}: origin set here'
            self._say(message)
        return ok, message

    def mark_second(self, joint_index, angle_rad):
        """PITCH: this position is `angle_rad` (straight down: -pi/2)."""
        if self.busy or self.bench.moving:
            return False, 'Not while moving'
        cal = self.cal(joint_index)
        if cal.origin is None:
            return False, 'Mark level (the origin) first'
        if abs(angle_rad) < 1e-6:
            return False, 'The second angle can\'t be 0 (that is the origin)'
        cal.second = self.bench.steps[joint_index]
        cal.second_angle = angle_rad
        message = f'{self.joint(joint_index).name}: {math.degrees(angle_rad):g} deg marked'
        self._say(message)
        return True, message

    def go_origin(self, joint_index):
        return self._run(self._move(joint_index, lambda: self.cal(joint_index).origin))

    def reset(self, joint_index):
        self.cals.pop(joint_index, None)
