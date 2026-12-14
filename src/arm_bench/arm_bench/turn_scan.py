"""The Home & offset tab's turn scan (THETA, YAW: full-turn gate joints): steps per full turn
by running THROUGH the gate, reading it from STATUS's stops= (bench build) as it goes. No
HOME, and no stops at the gate in the middle of a turn.

The tab has two edges. Edge A blocks the gate first turning in the homing direction
(clockwise); edge B blocks it first turning the other way.

  1. Find (clockwise, FAST_FACTOR x the slow homing speed): on until the gate trips and the
     tab has passed, then stop. Where edge A and edge B are, roughly; not a measurement.
  2. `turns` measured rotations, alternating counterclockwise, clockwise, counterclockwise...
     Each is one run: slow through the gate it starts next to (the first edge), fast round
     to SLOW_ZONE_DEG short of the same edge a turn on, slow through it and on past the tab.
     One turn = that edge to the same edge again, in the same direction, so the tab's width
     and any slack drop out. Each rotation refines the turn and the edges for the next.
  3. Unwind: fast back to where step 1 started, so the cables end as they began.

"Slow" is the homing speed (accurate edges); fast legs never cross the gate. Each edge is
placed halfway between the last reading before the gate changed and the first reading after
(a reading per STATUS poll, ~50 per second): within half a poll's travel (Yaw at its homing
speed: about +-7 steps). If that is not precise enough, the firmware can time-stamp the
edges itself (a GATESCAN command; not built).

The first plan uses arm.yaml's steps_per_unit: if it is off by more than the slow zone
(10 deg in a turn, ~3%), an edge is crossed fast or missed, and the scan says so.
"""

import math
from dataclasses import dataclass, field

from arm_bridge import protocol as p

from arm_bench import calibrate
from arm_bench.bench import steps_to_display

SLOW_TURNS = 3            # measured rotations by default: CCW, CW, CCW
MAX_TURNS = 5             # alternating, so the cables never wind more than about a turn
FAST_FACTOR = 2.0         # fast legs: this x the slow (homing) speed
SLOW_ZONE_DEG = 10.0      # slow down this far before each gate edge
OVERSHOOT_TURN = 0.04     # past the tab at each end, as a fraction of a turn (~14 deg)
SEARCH_SLACK = 0.1        # the find goes at most a turn and this much more (and the tab)


def edges(samples, blocked):
    """[(position, level)] readings in time order -> [(edge position, 'block' | 'open')]:
    each change placed halfway between the readings around it."""
    out = []
    for (p0, l0), (p1, l1) in zip(samples, samples[1:]):
        if l0 != l1:
            out.append(((p0 + p1) / 2, 'block' if l1 == blocked else 'open'))
    return out


def blocks(samples, blocked):
    """The positions where the gate became blocked, in time order."""
    return [pos for pos, kind in edges(samples, blocked) if kind == 'block']


def rotation_legs(x, way, a, b, turn, slow_zone, overshoot):
    """One measured rotation from position x, in "forward" units (+ = the homing direction):
    [(target, 'fast' | 'slow')]. way +1: through edge A (blocks going +; a = any instance of
    it), way -1: through edge B (b). The edges come round every `turn`. The first edge is the
    nearest one ahead; the rotation ends past the tab a turn on."""
    if way > 0:
        first = a + math.ceil((x - a) / turn) * turn
        width = (b - a) % turn           # the tab: edge A to edge B, going +
    else:
        first = b + math.floor((x - b) / turn) * turn
        width = (b - a) % turn
    legs = []
    zone = first - way * slow_zone
    if way * (zone - x) > 0:
        legs.append((zone, 'fast'))
    legs.append((first + way * (width + overshoot), 'slow'))
    legs.append((first + way * (turn - slow_zone), 'fast'))
    legs.append((first + way * (turn + width + overshoot), 'slow'))
    return legs


@dataclass
class TurnResult:
    forward: list = field(default_factory=list)    # steps per turn, homing direction (A-A)
    backward: list = field(default_factory=list)   # steps per turn, the other way (B-B)
    gap: float = None                              # mean |A - B|: tab width + slack, steps
    found: tuple = (0, 0)                          # edges A and B seen while measuring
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


def tab_gap(a_edges, b_edges, turn):
    """Mean distance from each edge A to the edge B of the same tab (the nearest one), or
    None."""
    gaps = []
    for x in a_edges:
        near = [abs(x - y) for y in b_edges if abs(x - y) < turn / 2]
        if near:
            gaps.append(min(near))
    return sum(gaps) / len(gaps) if gaps else None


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
    """Runs the scan on a Bench; tick() from the window's timer (after bench.poll). busy
    until done; then `result` (TurnResult) or `failed`."""

    def __init__(self, bench, joint_index, turns=SLOW_TURNS, known=None):
        """known(joint_index) -> (ok, message): make the board know every joint (HomeOffset.
        _known: SETPOS them where they are if it doesn't) so the joint can move. The scan
        only needs relative positions: a count from an earlier HOME is kept."""
        self.bench = bench
        self.known = known
        self.i = joint_index
        self.turns = turns
        self.j = bench.arm_config.joints[joint_index]
        self.dir = calibrate.board_dir(self.j)   # board steps per forward step
        self.phase = None          # 'find', 'rotate', 'unwind', 'stopping', or None when done
        self.run = None            # no HOME any more (HomeOffset reads it)
        self.ways = [-1 if k % 2 == 0 else 1 for k in range(turns)]   # CCW first
        self.k = 0                 # the measured rotation running
        self.samples = []          # this move's (forward position, gate level) readings
        self.turn = None           # steps per turn: arm.yaml's, then measured
        self.a = self.b = None     # forward position of an edge A / edge B
        self.start_pos = None      # board steps where the find started
        self.a_edges, self.b_edges = [], []
        self.forward, self.backward = [], []
        self.result = None
        self.message = ''
        self.failed = False

    @property
    def busy(self):
        return self.phase is not None

    def _spu(self):
        return abs(self.j.steps_per_unit)

    def _speed(self):
        """The slow (homing) speed and its accel, display units (bench.move_to)."""
        h = self.j.homing
        return (steps_to_display(self.j, h.speed * self._spu()),
                steps_to_display(self.j, h.accel * self._spu()))

    def _deg(self, deg):
        """Degrees of the joint as forward steps, from the turn as now known."""
        return self.turn * deg / 360.0

    def start(self):
        j = self.j
        if calibrate.kind(j) != 'turn':
            return False, f'The turn scan is for {", ".join(calibrate.FULL_TURN)} only'
        if not 1 <= self.turns <= MAX_TURNS:
            return False, f'Measured turns: 1..{MAX_TURNS}'
        if 'stops' not in self.bench.board:
            return False, ('The board sends no stops= in STATUS: flash the current bench '
                           'firmware (arm_firmware_v3, BENCH_TESTS 1)')
        if self.known is not None:
            ok, message = self.known(self.i)
            if not ok:
                return False, message
        try:
            self.bench.bridge._read_status()
        except Exception as e:   # noqa: BLE001 - LinkError
            return False, f'No status: {e}'
        if self.bench.steps is None:
            return False, 'Not connected'
        self.turn = 2 * math.pi * self._spu()
        self.start_pos = self.bench.steps[self.i]
        h = j.homing
        far = self.turn * (1 + SEARCH_SLACK) + (h.flag_width * self._spu()
                                                + self._deg(360 * OVERSHOOT_TURN))
        if not self._go('find', [(self._here() + far, 'fast')]):
            return False, self.message
        self.message = f'Turn scan: finding {j.name}\'s gate (fast, clockwise)...'
        return True, ''

    def stop(self):
        if self.phase is not None:
            self._fail('Stopped')

    def _fail(self, message):
        self.phase = None
        self.failed = True
        self.message = f'Turn scan: {message}'

    def _here(self):
        return self.dir * self.bench.steps[self.i]

    def _go(self, phase, legs):
        """Start one run through `legs` [(forward position, 'fast' | 'slow')]."""
        slow, accel = self._speed()
        speeds = {'slow': slow, 'fast': FAST_FACTOR * slow}
        board = [(round(self.dir * u), speeds[kind], accel) for u, kind in legs]
        ok, message = self.bench.move_legs(self.i, board)
        if not ok:
            self._fail(message)
            return False
        self.phase = phase
        self.samples = []
        return True

    def _rotate(self):
        """Start the next measured rotation."""
        way = self.ways[self.k]
        legs = rotation_legs(self._here(), way, self.a, self.b, self.turn,
                             self._deg(SLOW_ZONE_DEG), self._deg(360 * OVERSHOOT_TURN))
        if self._go('rotate', legs):
            spin = 'clockwise' if way > 0 else 'counterclockwise'
            self.message = (f'Turn scan: turn {self.k + 1} of {self.turns}, {spin} (edge '
                            f'{"A" if way > 0 else "B"}; slow {SLOW_ZONE_DEG:g} deg each side '
                            'of the gate)...')

    def tick(self):
        b = self.bench
        if self.phase is None:
            return
        if not b.connected:
            self._fail('Disconnected')
            return
        stops = b.board.get('stops')
        steps = b.steps
        if stops and steps is not None:
            self.samples.append((self.dir * steps[self.i],
                                 p.parse_positions(stops)[self.i]))
        blocked = self.j.homing.blocked_reads
        if self.phase == 'find' and b.moving:
            # Stop once the tab has passed (blocked, then clear again) and the overshoot.
            found = edges(self.samples, blocked)
            kinds = [kind for _, kind in found]
            if 'block' in kinds and 'open' in kinds[kinds.index('block'):]:
                opened = next(pos for pos, kind in found[kinds.index('block'):]
                              if kind == 'open')
                if self._here() >= opened + self._deg(360 * OVERSHOOT_TURN):
                    b.stop()
                    self.phase = 'stopping'
            return
        if b.moving:
            return
        if b.board.get('state') == p.FAULT:
            self._fail(b.bridge.message or 'fault')
            return
        if self.phase in ('find', 'stopping'):
            self._found(blocked)
        elif self.phase == 'rotate':
            self._measured(blocked)
        elif self.phase == 'unwind':
            self._finish()

    def _found(self, blocked):
        found = edges(self.samples, blocked)
        kinds = [kind for _, kind in found]
        if 'block' not in kinds or 'open' not in kinds[kinds.index('block'):]:
            self._fail('the gate never tripped in a turn: is it plugged in (check the endstop '
                       'graph), or is arm.yaml\'s steps_per_unit far off?')
            return
        first = kinds.index('block')
        self.a = found[first][0]
        self.b = next(pos for pos, kind in found[first:] if kind == 'open')
        self._rotate()

    def _measured(self, blocked):
        way = self.ways[self.k]
        seen = blocks(self.samples, blocked)
        if len(seen) != 2:
            self._fail(f'turn {self.k + 1}: the gate blocked {len(seen)} times, wanted 2: is '
                       'arm.yaml\'s steps_per_unit more than ~3% off (try Measure full turns), '
                       'or the gate missed (check the endstop graph)?')
            return
        turn = round(abs(seen[1] - seen[0]))
        (self.forward if way > 0 else self.backward).append(turn)
        (self.a_edges if way > 0 else self.b_edges).extend(seen)
        measured = self.forward + self.backward
        self.turn = sum(measured) / len(measured)
        if way > 0:
            self.a = seen[1]
        else:
            self.b = seen[1]
        self.k += 1
        if self.k < self.turns:
            self._rotate()
            return
        if self.bench.steps[self.i] == self.start_pos:
            self._finish()
        elif self._go('unwind', [(self.dir * self.start_pos, 'fast')]):
            self.message = 'Turn scan: unwinding back to the start (fast)...'

    def _finish(self):
        self.phase = None
        r = TurnResult(forward=self.forward, backward=self.backward,
                       found=(len(self.a_edges), len(self.b_edges)),
                       gap=tab_gap(self.a_edges, self.b_edges, self.turn))
        self.result = r
        cw = ', '.join(map(str, r.forward)) or '-'
        ccw = ', '.join(map(str, r.backward)) or '-'
        self.message = (f'Turn scan: {self.j.name} turns {cw} clockwise, {ccw} '
                        f'counterclockwise (spread {r.spread} steps)')
