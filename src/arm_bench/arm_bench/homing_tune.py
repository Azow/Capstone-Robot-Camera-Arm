"""The Homing tab's logic, without the window: one tuning run's StallGuard trace, what it says,
and the values to suggest for arm.yaml's `homing:` block. Also the auto-sgt search.

A run is either a HOME <joint> TRACE (the firmware's own sequence: fast search, then touches,
each pass sending an SG event per reading and a TOUCH where it stopped) or a bench SGSCAN (a
plain move streaming readings, for seeing the free-running level). See D-38 / D-36 in
docs/control_system_decisions.md for the detector these numbers feed.

Nothing here writes arm.yaml: the suggestions are text to copy in by hand, so arm.yaml keeps
its comments.
"""

import statistics
from dataclasses import dataclass, field

from arm_bridge import protocol as p

# The TMC5160's free-running SG_RESULT is easiest to read in this band: well clear of 0 (the
# stall) and of 1023 (the top, where a change can't show).
SGT_TARGET = (300, 500)
KEEP_RUNS = 6             # runs kept for overlaying
SGT_RANGE = (-64, 63)
DROP_RANGE = (0.2, 0.7)
DROP_SIGMAS = 6           # suggest a threshold this many noise sigmas under the baseline
BACKSTOP_SHARE = 0.3      # TMC2209: DIAG trips at SG <= 2 x SGTHRS; put that at 30 % of free
SPREAD_MARGIN = 3         # suggest max_spread = this x the measured spread (at least 2 full
SPREAD_MIN_FULL_STEPS = 2  # steps)


@dataclass
class Pass:
    """One approach's readings: (position steps, [reading per driver], base, thr)."""
    number: int
    samples: list = field(default_factory=list)
    touch: int = None          # where it stopped (steps), if it did
    how: str = ''              # 'drop' or 'hard'

    def readings(self):
        return [min(r) for _, r, _, _ in self.samples]

    def baseline(self):
        """The firmware's learned baseline for this pass (its first SG with base >= 0)."""
        for _, _, base, _ in self.samples:
            if base >= 0:
                return base
        return None


@dataclass
class Run:
    """One HOME TRACE or SGSCAN."""
    joint: str                 # board name
    kind: str                  # 'home' or 'scan'
    direction: int             # toward the stop (home) or the scan's direction
    settings: dict = field(default_factory=dict)   # the HomingConfig values it ran with
    passes: dict = field(default_factory=dict)     # number -> Pass
    result: object = None      # the HOMED / FAULT / SCANNED / STOPPED event
    events: list = field(default_factory=list)     # where ArmBridge appends trace events

    @property
    def finished(self):
        return self.result is not None

    def take(self, events=()):
        """Sort the trace events collected so far (and any result events) into passes."""
        for event in list(self.events) + list(events):
            self._add(event)
        self.events.clear()

    def _add(self, e):
        v = e.values
        if e.name == p.SG:
            n = int(v.get('pass', 0))
            sg = [int(x) for x in v.get('sg', '0').split(',')]
            self.passes.setdefault(n, Pass(n)).samples.append(
                (int(float(v.get('pos', 0))), sg, int(v.get('base', -1)), int(v.get('thr', -1))))
        elif e.name == p.TOUCH:
            n = int(v.get('pass', 0))
            ps = self.passes.setdefault(n, Pass(n))
            ps.touch, ps.how = int(float(v.get('pos', 0))), v.get('how', '')
        elif e.name in (p.HOMED, p.EVENT_FAULT, p.SCANNED, p.STOPPED):
            if e.name != p.EVENT_FAULT or v.get('code') == p.HOME_FAILED or not self.result:
                self.result = e

    @property
    def ok(self):
        return self.result is not None and self.result.name in (p.HOMED, p.SCANNED)

    # ----- what the trace says -------------------------------------------------

    def curve(self, number):
        """One pass as (distance to its stopping point in steps, reading) pairs: 0 is where
        it stopped, approaching from below (negative), so every pass lines up."""
        ps = self.passes[number]
        if not ps.samples:
            return []
        end = ps.touch if ps.touch is not None else ps.samples[-1][0]
        return [((pos - end) * self.direction, min(r)) for pos, r, _, _ in ps.samples]

    def free_level(self):
        """(mean, stdev) of the readings moving freely: every reading before the last quarter
        of each pass (the end may be the stop)."""
        values = []
        for ps in self.passes.values():
            r = ps.readings()
            values += r[:max(1, len(r) * 3 // 4)] if self.kind == 'home' or self.hit else r
        if len(values) < 2:
            return (values[0], 0.0) if values else (None, None)
        return statistics.mean(values), statistics.pstdev(values)

    @property
    def hit(self):
        return bool(self.result and self.result.name == p.SCANNED
                    and self.result.values.get('hard') == '1')

    def touch_spread(self):
        """Steps between the touches' extremes (the slow passes only), or None."""
        touches = [ps.touch for n, ps in self.passes.items() if n > 0 and ps.touch is not None]
        return max(touches) - min(touches) if len(touches) >= 2 else None

    def hard_touches(self):
        return sum(1 for ps in self.passes.values() if ps.how == 'hard')


def _clamp(x, lo, hi):
    return max(lo, min(hi, x))


def suggest(joint, kind, run):
    """Suggested `homing:` values from a run, as (changes, notes): changes maps arm.yaml key
    -> value; notes are sentences on why, or on what else to try. kind: 'TMC5160'/'TMC2209'."""
    h = joint.homing
    changes, notes = {}, []
    base, noise = run.free_level()
    if base is None:
        return changes, ['No readings yet']
    if run.result is not None and run.result.name == p.HOMED:
        base = float(run.result.values.get('base', base))
        noise = float(run.result.values.get('noise', noise))
    if kind == 'TMC5160':
        lo, hi = SGT_TARGET
        if base < lo:
            notes.append(f'The free-running reading ({base:.0f}) is low: raise sgt (Auto sgt '
                         'finds one) so a stall has room to show.')
        elif base > hi + 200:
            notes.append(f'The free-running reading ({base:.0f}) is near the top: lower sgt.')
    else:
        sgthrs = int(_clamp(round(BACKSTOP_SHARE * base / 2), 1, 255))
        if sgthrs != h.sgt:
            changes['sgt'] = sgthrs
        notes.append(f'sgt (SGTHRS) {sgthrs}: the DIAG backstop trips at SG <= {2 * sgthrs}, '
                     f'{100 * BACKSTOP_SHARE:.0f} % of the free-running {base:.0f}.')
    if base > 0 and noise is not None:
        drop = round(_clamp(DROP_SIGMAS * noise / base, *DROP_RANGE), 2)
        if abs(drop - h.drop) >= 0.05:
            changes['drop'] = drop
        notes.append(f'drop {drop}: the threshold {DROP_SIGMAS} noise sigmas ({noise:.0f}) '
                     f'under the baseline {base:.0f}.')
    if run.kind == 'home':
        hard = run.hard_touches()
        if hard:
            notes.append(f'{hard} stop(s) were caught by the backstop, not the drop: the drop '
                         'came too late. Lower drop, filter or confirm, or slow the approach.')
        spread = run.touch_spread()
        if spread is not None:
            floor = SPREAD_MIN_FULL_STEPS * joint.microsteps
            limit = max(SPREAD_MARGIN * spread, floor) / abs(joint.steps_per_unit)
            limit = float(f'{limit:.2g}')
            if abs(limit - h.max_spread) > 1e-9:
                changes['max_spread'] = limit
            notes.append(f'The touches spread {spread} steps; max_spread {limit:g} allows '
                         f'{SPREAD_MARGIN}x that.')
        if run.result is not None and run.result.name == p.EVENT_FAULT:
            notes.append(f'It failed: {run.result.values.get("reason")}.')
    return changes, notes


def yaml_lines(joint, changes):
    """The suggestion as arm.yaml lines, with what each was."""
    h = joint.homing
    return [f'{key}: {value:g}    # was {getattr(h, key):g}' for key, value in changes.items()]


class SgtSearch:
    """Auto sgt for TMC5160 joints: a binary search over sgt for a free-running reading in
    SGT_TARGET. Each probe is two scans of `steps`: away from the stop, then back toward it
    (Z reads differently up and down; the toward pass is the one homing sees). The joint
    ends where it started."""

    def __init__(self, toward, steps):
        self.toward = toward
        self.steps = steps
        self.lo, self.hi = SGT_RANGE
        self.sgt = None
        self.leg = None            # 'away' or 'toward'
        self.tried = []            # (sgt, free reading)
        self.done = False
        self.why = ''

    def next_scan(self):
        """(steps signed, sgt) for the next scan, or None when finished."""
        if self.done:
            return None
        if self.leg in (None, 'toward'):
            self.sgt = (self.lo + self.hi) // 2
            self.leg = 'away'
            return -self.toward * self.steps, self.sgt
        self.leg = 'toward'
        return self.toward * self.steps, self.sgt

    def scanned(self, run):
        """Feed the finished scan's Run."""
        if self.leg == 'away':
            return
        level, _ = run.free_level()
        level = 0 if level is None else level
        self.tried.append((self.sgt, level))
        lo, hi = SGT_TARGET
        if lo <= level <= hi:
            self.done, self.why = True, f'sgt {self.sgt} reads {level:.0f} moving freely'
        elif level < lo:
            self.lo = self.sgt + 1
        else:
            self.hi = self.sgt - 1
        if not self.done and self.lo > self.hi:
            self.sgt, level = min(self.tried, key=lambda t: abs(t[1] - sum(SGT_TARGET) / 2))
            self.done = True
            self.why = (f'nothing reads {lo}..{hi}; closest: sgt {self.sgt} reads {level:.0f} '
                        '(check the current and speed)')

    @property
    def best(self):
        return self.sgt if self.done else None
