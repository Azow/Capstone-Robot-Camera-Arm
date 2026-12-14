"""The Home & offset tab's turn scan (THETA, YAW: full-turn gate joints): steps per full turn
by running THROUGH the gate at a steady speed, in both directions, reading the gate from
STATUS's stops= (bench build) as it goes. No HOME stops at the gate in the middle of it.

The tab has two edges. Edge A blocks the gate first turning in the homing direction
(clockwise); edge B blocks it first turning the other way.

  1. HOME (homing direction, to the gate): the joint ends just before edge A.
  2. Homing direction, slow homing speed: through edge A `turns` + 1 times, then on past the
     tab (OVERSHOOT). One turn = edge A to the next edge A.
  3. Back the other way, same speed: through edge B `turns` + 1 times, then on past the tab.
     One turn = edge B to the next edge B. This unwinds the cables: it ends near the start.

Each edge is placed halfway between the last reading before the gate changed and the first
reading after (a reading per STATUS poll, ~50 per second): within half a poll's travel
(Yaw at its homing speed: about +-7 steps). Edge to the same edge in the same direction, so
the tab's width and any slack drop out of each turn. If that is not precise enough, the
firmware can time-stamp the edges itself (a GATESCAN command; not built).

The move lengths use arm.yaml's steps_per_unit, with margins: if it is far off, fewer edges
are found than asked for, and the scan says so.
"""

import math
from dataclasses import dataclass, field

from arm_bridge import protocol as p

from arm_bench import calibrate
from arm_bench.bench import steps_to_display

MAX_TURNS = 3             # per direction (the cables allow 2-3 turns)
OVERSHOOT_TURN = 0.04     # past the tab at each end, as a fraction of a turn (~14 deg)
SLACK_PER_TURN = 0.03     # extra per turn asked for, in case steps_per_unit is off


def edges(samples, blocked):
    """[(position, level)] readings in time order -> [(edge position, 'block' | 'open')]:
    each change placed halfway between the readings around it."""
    out = []
    for (p0, l0), (p1, l1) in zip(samples, samples[1:]):
        if l0 != l1:
            out.append(((p0 + p1) / 2, 'block' if l1 == blocked else 'open'))
    return out


@dataclass
class TurnResult:
    forward: list = field(default_factory=list)    # steps per turn, homing direction (A-A)
    backward: list = field(default_factory=list)   # steps per turn, the other way (B-B)
    gap: float = None                              # mean |A - B|: tab width + slack, steps
    found: tuple = (0, 0)                          # edges A and B seen
    problem: str = ''

    @property
    def turns(self):
        return self.forward + self.backward

    @property
    def mean(self):
        return sum(self.turns) / len(self.turns) if self.turns else None

    @property
    def spread(self):
        return max(self.turns) - min(self.turns) if self.turns else None


def analyze(forward_samples, backward_samples, blocked, turns):
    """The turns from the two scans' readings: A = 'block' edges going forward, B = 'block'
    edges coming back."""
    a = [pos for pos, kind in edges(forward_samples, blocked) if kind == 'block']
    b = [pos for pos, kind in edges(backward_samples, blocked) if kind == 'block']
    r = TurnResult(found=(len(a), len(b)))
    r.forward = [round(abs(y - x)) for x, y in zip(a, a[1:])][:turns]
    r.backward = [round(abs(y - x)) for x, y in zip(b, b[1:])][:turns]
    if len(a) < turns + 1 or len(b) < turns + 1:
        r.problem = (f'found edge A {len(a)} and edge B {len(b)} times, wanted {turns + 1} '
                     'each: is arm.yaml\'s steps_per_unit far off (try Measure full turns), '
                     'or the gate missed (check the endstop graph)?')
    # Each B is the same tab as the A at about the same place: pair them up.
    gaps = [min(abs(x - y) for y in b) for x in a] if a and b else []
    if gaps:
        r.gap = sum(gaps) / len(gaps)
    return r


def to_result(joint, r):
    """A TurnResult as a calibrate.Result: steps_per_unit, for snippet()."""
    out = calibrate.Result()
    if r.problem or not r.turns:
        out.warnings.append(r.problem or 'No turns measured')
        return out
    spu = math.copysign(r.mean / (2 * math.pi), joint.steps_per_unit)
    change = (abs(spu) / abs(joint.steps_per_unit) - 1) * 100
    key = ('steps_per_unit',)
    out.values[key] = round(spu, 4)
    out.notes[key] = (f'turn scan: {len(r.forward)}+{len(r.backward)} turns, spread '
                      f'{r.spread}; {change:+.2f}% vs now ({joint.steps_per_unit:.4f})')
    return out


class TurnScan:
    """Runs the scan on a Bench; tick() from the window's timer (after bench.poll). Home
    first (start() does it). busy until done; then `result` (TurnResult) or `failed`."""

    def __init__(self, bench, joint_index, turns, known=None):
        """known(joint_index) -> (ok, message): after HOME, make the board know every joint
        (HomeOffset._known: SETPOS the others where they are) so the joint can move."""
        self.bench = bench
        self.known = known
        self.i = joint_index
        self.turns = turns
        self.j = bench.arm_config.joints[joint_index]
        self.phase = None          # 'home', 'forward', 'backward', or None when done
        self.run = None
        self.samples = {'forward': [], 'backward': []}
        self.result = None
        self.message = ''
        self.failed = False

    @property
    def busy(self):
        return self.phase is not None

    def _per_turn(self):
        return 2 * math.pi * abs(self.j.steps_per_unit)

    def _speed(self):
        """The slow homing speed and its accel, display units (bench.move_to)."""
        spu = abs(self.j.steps_per_unit)
        h = self.j.homing
        return (steps_to_display(self.j, h.speed * spu),
                steps_to_display(self.j, h.accel * spu))

    def start(self):
        j = self.j
        if calibrate.kind(j) != 'turn':
            return False, f'The turn scan is for {", ".join(calibrate.FULL_TURN)} only'
        if not 1 <= self.turns <= MAX_TURNS:
            return False, f'Turns per direction: 1..{MAX_TURNS}'
        if 'stops' not in self.bench.board:
            return False, ('The board sends no stops= in STATUS: flash the current bench '
                           'firmware (arm_firmware_v3, BENCH_TESTS 1)')
        ok, message = self.bench.home_trace(self.i)
        if not ok:
            return False, message
        self.run = self.bench.tune_run
        self.phase = 'home'
        self.message = f'Turn scan: homing {j.name}...'
        return True, ''

    def stop(self):
        if self.phase is not None:
            self._fail('Stopped')

    def _fail(self, message):
        self.phase = None
        self.failed = True
        self.message = f'Turn scan: {message}'

    def _move(self, phase, distance):
        """One steady move of `distance` steps (signed, board steps) for `phase`."""
        b = self.bench
        speed, accel = self._speed()
        target = b.steps[self.i] + round(distance)
        ok, message = b.move_to(self.i, target, speed, accel)
        if not ok:
            self._fail(message)
            return
        self.phase = phase
        way = 'clockwise' if phase == 'forward' else 'counterclockwise'
        edge = 'A' if phase == 'forward' else 'B'
        self.message = (f'Turn scan: {way} through edge {edge} {self.turns + 1} times '
                        f'(about {abs(distance) / self._per_turn():.1f} turns)...')

    def _distance(self):
        """Steps each scan moves: the turns, a margin for steps_per_unit being off, and the
        tab and the overshoot at the ends."""
        turn = self._per_turn()
        h = self.j.homing
        spu = abs(self.j.steps_per_unit)
        ends = h.backoff * spu + h.flag_width * spu + 2 * OVERSHOOT_TURN * turn
        return self.turns * turn * (1 + SLACK_PER_TURN) + ends

    def tick(self):
        b = self.bench
        if self.phase is None:
            return
        if not b.connected:
            self._fail('Disconnected')
            return
        if self.phase == 'home':
            if not self.run.finished:
                return
            if self.run.result is None or self.run.result.name != p.HOMED:
                self._fail(b.bridge.message or 'homing failed')
                return
            if self.known is not None:
                ok, message = self.known(self.i)
                if not ok:
                    self._fail(message)
                    return
            try:
                b.bridge._read_status()     # IDLE again, and the new count
            except Exception as e:   # noqa: BLE001 - LinkError
                self._fail(f'No status: {e}')
                return
            # Homing ended just before edge A (on the approach side): go the homing way.
            self._move('forward', calibrate.board_dir(self.j) * self._distance())
            return
        # A scan: keep every reading of this joint's position and its gate.
        stops = b.board.get('stops')
        steps = b.steps
        if stops and steps is not None:
            self.samples[self.phase].append((steps[self.i], p.parse_positions(stops)[self.i]))
        if b.moving:
            return
        if b.board.get('state') == p.FAULT:
            self._fail(b.bridge.message or 'fault')
            return
        if self.phase == 'forward':
            # Back the same way plus the overshoot: past the first tab again at the end.
            back = self._distance() + OVERSHOOT_TURN * self._per_turn()
            self._move('backward', -calibrate.board_dir(self.j) * back)
            return
        self.phase = None
        blocked = self.j.homing.blocked_reads
        self.result = analyze(self.samples['forward'], self.samples['backward'], blocked,
                              self.turns)
        if self.result.problem:
            self.failed = True
            self.message = f'Turn scan: {self.result.problem}'
            return
        r = self.result
        self.message = (f'Turn scan: {self.j.name} turns {", ".join(map(str, r.forward))} '
                        f'clockwise, {", ".join(map(str, r.backward))} counterclockwise '
                        f'(spread {r.spread} steps)')
