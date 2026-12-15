"""The fake board's homing: stall (D-38, D-36), HOME's whole sequence and the bench SGSCAN;
and an optical gate (D-40, GateSim at the end).

Mirrors firmware/arm_firmware_v3's homing (Protocol::cmdHome .. finishHoming) closely enough
to tune against: the same moves, the same StallGuard detector (learn a baseline, then watch
for a drop), the same events. The physics are made up:

- every joint with a HOMECFG has a hard stop at its stop_pos, in "true" steps. The board's
  counted position starts out true; pushing into the stop slips steps (the count runs on,
  the truth doesn't), as a real stepper would;
- for the last few full steps before the stop the load rises (a belt stretching, or the
  lens's gears), so the reading falls toward 0;
- readings: a free-running level that depends on the driver and sgt (and Z going up reads
  lower: it lifts the arm), plus noise.

No ramps: every move runs at its rate from the start; the settle time is still skipped.
"""

import math
import random

from arm_bridge import protocol as p

SETTLE_S = 0.060          # the firmware's kHomeSettleMs
UART_SAMPLE_S = 0.010     # kUartSampleMs: a TMC2209 reading at most this often
NOISE_SIGMAS = 4.0        # kNoiseSigmas
MIN_BASELINE = 30         # kMinBaseline
DRIFT_DIV = 32.0          # kDriftDiv
STRETCH_FULL_STEPS = {'5160': 6, '2209': 8}   # the load rises over this many full steps
NOISE = {'5160': 12.0, '2209': 15.0}
Z = p.JOINTS.index('Z')


def free_reading(kind, sgt, joint, direction):
    """The made-up free-running reading: TMC5160 SG_RESULT rises with sgt; TMC2209's doesn't
    depend on SGTHRS. Z going up lifts the arm, so reads lower."""
    if kind == '5160':
        level = 350 + 15 * sgt - (120 if joint == Z and direction > 0 else 0)
        return max(0.0, min(1023.0, level))
    return 250.0


class Track:
    """One driver's readings during one approach: the firmware's SgTrack and its rules."""

    def __init__(self, sg):
        self.sg = sg              # the HOMESG settings (dict)
        self.n = 0
        self.sum = self.sum_sq = 0.0
        self.base = self.noise = self.thr = None
        self.window = []
        self.below = 0
        self.just_learned = False

    @property
    def learned(self):
        return self.base is not None

    def add(self, reading):
        """Feed one reading. Returns 'stall', 'low_baseline' or None."""
        sg = self.sg
        self.just_learned = False
        if self.n < sg['learn']:
            self.n += 1
            self.sum += reading
            self.sum_sq += reading * reading
            if self.n == sg['learn']:
                self.base = self.sum / self.n
                self.noise = math.sqrt(max(0.0, self.sum_sq / self.n - self.base ** 2))
                self.just_learned = True
                if sg['drop'] and self.base < MIN_BASELINE:
                    return 'low_baseline'
            return None
        self.window = (self.window + [reading])[-sg['filter']:]
        avg = sum(self.window) / len(self.window)
        depth = max(self.base * sg['drop'] / 100, NOISE_SIGMAS * self.noise)
        self.thr = self.base - depth
        if sg['drop'] and len(self.window) == sg['filter'] and avg < self.thr:
            self.below += 1
            if self.below >= sg['confirm']:
                return 'stall'
        else:
            self.below = 0
            if avg > self.base - depth / 2:
                self.base += (avg - self.base) / DRIFT_DIV
        return None


class HomingSim:
    """One HOME (or SGSCAN) in progress on a BoardSim. update() advances it; it returns event
    lines and, once done, sets `finished`."""

    NOT_FOUND = 'no_stall'   # the FAULT reason when a search finds nothing

    def __init__(self, board, joint, cfg, sg, now, trace=False, scan=None):
        """cfg/sg: HOMECFG/HOMESG values (dicts). scan: (steps, stop) for SGSCAN."""
        self.board = board
        self.joint = joint
        self.cfg = cfg
        self.sg = sg
        self.kind = board.joint_driver_kind(joint)
        self.microsteps = board.joint_microsteps(joint)
        self.n_drivers = board.joint_driver_count(joint)
        self.trace = trace
        self.scan = scan
        self.rng = board.rng
        self.finished = False
        self.stop_requested = False
        self.pass_ = 0
        self.touches = []
        self.hard = 0
        self.searched = 0
        self.fail = None
        self.last_base = self.last_noise = -1
        self.median = self.spread = 0
        if scan:
            steps, _ = scan
            self._start('scan', 1 if steps > 0 else -1, abs(steps), True, cfg['rate'], now)
        elif cfg['clearance']:
            self._start('clear', -cfg['dir'], cfg['clearance'], True, cfg['fast_rate'], now)
        else:
            self._start_fast(now)

    # ----- moves -------------------------------------------------------------

    def _start(self, step, direction, total, to_target, rate, now):
        self.step = step
        self.move = {'dir': direction, 'total': total, 'to_target': to_target, 'rate': rate,
                     't0': now, 'done': 0, 'last_sample': None, 'last_sample_t': -1e9,
                     'tracks': [Track(self.sg) for _ in range(self.n_drivers)],
                     'hard': False}

    def _start_fast(self, now):
        self.pass_ = 0
        self._start('fast', self.cfg['dir'], self.cfg['search'], False, self.cfg['fast_rate'],
                    now)

    def _watching(self):
        return self.step in ('fast', 'touch', 'scan')

    # ----- the pretend joint ---------------------------------------------------

    @property
    def stop_true(self):
        return self.cfg['stop']

    def _true(self):
        return self.board.pos[self.joint] + self.board.true_off[self.joint]

    def _remaining(self, direction):
        """True steps left to the stop in `direction` (None: no stop that way). The homing
        stop is at stop_pos; the board may have a far stop the other way (far_stops)."""
        if direction == self.cfg['dir']:
            return (self.stop_true - self._true()) * direction
        far = self.board.far_stops.get(self.joint)
        return None if far is None else (far - self._true()) * direction

    def _one_step(self, direction):
        """Step the counted position; the truth follows unless pushed into the stop."""
        left = self._remaining(direction)
        self.board.pos[self.joint] += direction
        if left is not None and left <= 0:
            self.board.true_off[self.joint] -= direction   # slipped
            return True
        return False

    def _reading(self, direction):
        free = free_reading(self.kind, self.sg['sgt'], self.joint, direction)
        left = self._remaining(direction)
        stretch = STRETCH_FULL_STEPS[self.kind] * self.microsteps
        if left is not None and left <= 0:
            return self.rng.randint(0, 10)
        level = free if left is None or left >= stretch else free * left / stretch
        top = 1023 if self.kind == '5160' else 510
        noise = NOISE[self.kind] * min(1.0, level / 200) + 2   # quieter near 0, as on the bench
        return int(max(0, min(top, round(level + self.rng.gauss(0, noise)))))

    # ----- the loop ------------------------------------------------------------

    def update(self, now):
        out = []
        while not self.finished:
            result = self._advance(now, out)
            if result is None:
                break
            self._next(result, now, out)
        return out

    def _advance(self, now, out):
        """Run the current move up to `now`. Returns how it ended, or None if still going."""
        m = self.move
        speedup = self.board.home_speedup
        target = min(m['total'], int((now - m['t0']) * m['rate'] * speedup))
        if self.stop_requested:
            return 'stopped'
        settle = m['rate'] * SETTLE_S
        interval = self.microsteps
        if self.kind == '2209':
            interval = max(interval, m['rate'] * UART_SAMPLE_S)
        backstop = not self.scan or self.scan[1]
        while m['done'] < target:
            self._one_step(m['dir'])
            m['done'] += 1
            if not self._watching() or m['done'] < settle:
                continue
            if m['last_sample'] is not None and m['done'] - m['last_sample'] < interval:
                continue
            m['last_sample'] = m['done']
            readings = [self._reading(m['dir']) for _ in range(self.n_drivers)]
            stall = False
            for track, reading in zip(m['tracks'], readings):
                hard = (reading == 0 if self.kind == '5160'
                        else self.sg['sgt'] > 0 and reading <= 2 * self.sg['sgt'])
                if hard and backstop:
                    stall = m['hard'] = True
                if self.scan:
                    continue
                verdict = track.add(reading)
                if track.just_learned:
                    self.last_base, self.last_noise = round(track.base), round(track.noise)
                if verdict == 'low_baseline':
                    self.fail = 'low_baseline'
                elif verdict == 'stall':
                    stall = True
            if self.trace:
                t = m['tracks'][0]
                learned = not self.scan and t.learned and t.thr is not None
                out.append(p.format_event(
                    p.SG, **{'pass': self.pass_}, pos=round(self.board.pos[self.joint]),
                    sg=','.join(str(r) for r in readings),
                    base=round(t.base) if learned else -1, thr=round(t.thr) if learned else -1))
            if self.fail:
                return 'stopped'
            if stall:
                return 'stalled'
        if m['done'] >= m['total']:
            return 'arrived' if m['to_target'] else 'not_found'
        return None

    def _next(self, result, now, out):
        """What follows a finished move (the firmware's pollHoming)."""
        cfg, sg = self.cfg, self.sg
        stalled = result == 'stalled'
        if stalled and self.move['hard']:
            self.hard += 1
        step = self.step
        if step == 'scan':
            self._finish_scan(stalled, out)
        elif result == 'stopped':
            self._finish('stopped', out)
        elif step == 'clear':
            self._start_fast(now)
        elif step == 'retreat':
            self.pass_ = len(self.touches) + 1
            self._start('touch', cfg['dir'], 2 * cfg['retouch'], False, cfg['rate'], now)
        elif step == 'fast':
            self.searched = self.move['done']
            if not stalled:
                self._finish('not_found', out)
                return
            self._touch_event(out)
            self._set_pos(cfg['stop'])
            if sg['touches'] == 0:
                self._found()
                self._backoff(now, out)
            else:
                self._start('retreat', -cfg['dir'], cfg['retouch'], True, cfg['fast_rate'], now)
        elif step == 'touch':
            if not stalled:
                self._finish('not_found', out)
                return
            self._touch_event(out)
            self.touches.append(self.board.pos[self.joint])
            if len(self.touches) < sg['touches']:
                self._start('retreat', -cfg['dir'], cfg['retouch'], True, cfg['fast_rate'], now)
                return
            ordered = sorted(self.touches)
            self.median = ordered[len(ordered) // 2]
            self.spread = ordered[-1] - ordered[0]
            self._set_pos(self.board.pos[self.joint] + cfg['stop'] - self.median)
            if sg['max_spread'] and self.spread > sg['max_spread']:
                self.fail = 'spread'
                self._finish('not_found', out)
                return
            self._found()
            self._backoff(now, out)
        elif step == 'backoff':
            self._finish('arrived', out)

    def _backoff(self, now, out):
        """To exactly stop - dir x backoff, like the firmware's kBackoff."""
        cfg = self.cfg
        delta = cfg['stop'] - cfg['dir'] * cfg['backoff'] - round(self.board.pos[self.joint])
        if delta:
            self._start('backoff', 1 if delta > 0 else -1, abs(delta), True, cfg['rate'], now)
        else:
            self._finish('arrived', out)

    def _set_pos(self, steps):
        """Re-reference the count; the truth stays."""
        true = self._true()
        self.board.pos[self.joint] = float(steps)
        self.board.true_off[self.joint] = true - steps

    def _found(self):
        self.board.known[self.joint] = self.board.found[self.joint] = True

    def _touch_event(self, out):
        if self.trace:
            out.append(p.format_event(p.TOUCH, **{'pass': self.pass_},
                                      pos=round(self.board.pos[self.joint]),
                                      how='hard' if self.move['hard'] else 'drop'))

    def _finish(self, result, out):
        self.finished = True
        b = self.board
        name = p.JOINTS[self.joint]
        reason = self.fail or (self.NOT_FOUND if result == 'not_found' else None)
        if reason:
            b.forget()
            b.state = p.FAULT
            out.append(p.format_event(
                p.EVENT_FAULT, code=p.HOME_FAILED, joint=name, reason=reason,
                **{'pass': self.pass_}, searched=self.searched,
                spread=self.spread if len(self.touches) >= 2 else 0, base=self.last_base,
                noise=self.last_noise))
            return
        b.state = p.IDLE
        if result == 'stopped':
            out.append(p.format_event(p.STOPPED))
            return
        touches = ','.join(str(round(t - self.median)) for t in self.touches) or '-'
        out.append(p.format_event(
            p.HOMED, joint=name, pos=round(b.pos[self.joint]), searched=self.searched,
            touches=touches, spread=round(self.spread), hard=self.hard, base=self.last_base,
            noise=self.last_noise))

    def _finish_scan(self, stalled, out):
        self.finished = True
        b = self.board
        if stalled or self.fail:
            b.known[self.joint] = b.found[self.joint] = False
        b.state = p.IDLE
        if self.stop_requested and not stalled:
            out.append(p.format_event(p.STOPPED))
            return
        out.append(p.format_event(p.SCANNED, joint=p.JOINTS[self.joint],
                                  pos=round(b.pos[self.joint]), moved=self.move['done'],
                                  hard=int(stalled)))


def gate_pin(board, joint):
    """The pretend gate's pin level on a BoardSim (see GateSim), or 1 (an input with no gate
    set up reads pulled up). For STATUS's stops= (bench build)."""
    cfg, gate = board.home_cfg.get(joint), board.home_gate.get(joint)
    if not cfg or not gate:
        return 1
    width = board.gate_width if board.gate_width is not None else max(1, cfg['clearance'] // 2)
    d = (board.pos[joint] + board.true_off[joint] - cfg['stop']) * cfg['dir']
    period = board.gate_periods.get(joint)
    if period:
        d %= period      # the tab comes round every turn
    return board.gate_level if 0 <= d < width else 1 - board.gate_level


class GateSim(HomingSim):
    """One HOME to an optical gate (D-40) on a BoardSim: the firmware's gate sequence
    (Protocol::pollGate). The pretend gate: a tab blocks it while the joint's true position
    is within board.gate_width steps of stop_pos on the homing direction's side, so it trips
    at stop_pos when approached in `dir`. Its pin reads board.gate_level while blocked; the
    board compares that with HOMEGATE's `blocked`, so a wrong one fails as on the arm. Each
    trip notes the position and then runs on for the firmware's slow-down distance."""

    NOT_FOUND = 'no_gate'

    def __init__(self, board, joint, cfg, gate, now, trace=False):
        self.board = board
        self.joint = joint
        self.cfg = cfg
        self.gate = gate
        self.sg = None            # no StallGuard: _start's tracks stay empty
        self.n_drivers = 0
        self.trace = trace
        self.scan = None
        self.finished = False
        self.stop_requested = False
        self.pass_ = 0
        self.touches = []
        self.hard = 0
        self.searched = 0
        self.fail = None
        self.last_base = self.last_noise = -1
        self.median = self.spread = 0
        self.last_trip = 0
        self.checked = False      # the polarity check (gate_wide) done
        self.check_moved = 0
        width = board.gate_width
        self.width = width if width is not None else max(1, cfg['clearance'] // 2)
        if self.blocked():
            self._search('clear', -cfg['dir'], cfg['clearance'], cfg['fast_rate'], False, now)
        else:
            self._start_fast(now)

    # ----- the pretend gate --------------------------------------------------

    def _tab(self):
        """True while the tab is in the gate."""
        d = (self._true() - self.cfg['stop']) * self.cfg['dir']
        period = self.board.gate_periods.get(self.joint)
        if period:
            d %= period      # the tab comes round every turn
        return 0 <= d < self.width

    def blocked(self):
        """The gate reads blocked, by HOMEGATE's polarity."""
        level = self.board.gate_level if self._tab() else 1 - self.board.gate_level
        return level == self.gate['blocked']

    # ----- moves -------------------------------------------------------------

    def _search(self, step, direction, total, rate, want_blocked, now):
        self._start(step, direction, total, False, rate, now)
        self.move.update(want=want_blocked, tripped=False, trip=None, run_on=0)

    def _move(self, step, direction, total, rate, now):
        self._start(step, direction, total, True, rate, now)
        self.move.update(want=None, tripped=False, trip=None, run_on=0)

    def _start_fast(self, now):
        self.pass_ = 0
        self._search('fast', self.cfg['dir'], self.cfg['search'], self.cfg['fast_rate'], True,
                     now)

    def _advance(self, now, out):
        m = self.move
        if self.stop_requested:
            return 'stopped'
        target = int((now - m['t0']) * m['rate'] * self.board.home_speedup)
        while m['done'] < target:
            if m['want'] is not None and not m['tripped'] and self.blocked() == m['want']:
                m['tripped'] = True
                m['trip'] = round(self.board.pos[self.joint])
                m['run_on'] = round(m['rate'] ** 2 / (2 * self.cfg['accel']))
                if m['run_on'] == 0:
                    return 'tripped'
            if not m['tripped'] and m['done'] >= m['total']:
                return 'arrived' if m['to_target'] else 'not_found'
            self.board.pos[self.joint] += m['dir']
            m['done'] += 1
            if m['tripped']:
                m['run_on'] -= 1
                if m['run_on'] <= 0:
                    return 'tripped'
        if m['to_target'] and m['done'] >= m['total']:
            return 'arrived'
        return None

    def _next(self, result, now, out):
        cfg, gate, step = self.cfg, self.gate, self.step
        tripped = result == 'tripped'
        pos = round(self.board.pos[self.joint])
        if result == 'stopped':
            self._finish('stopped', out)
        elif step == 'clear':
            if tripped:
                self._start_fast(now)
            else:
                self.fail = 'gate_stuck'
                self._finish('not_found', out)
        elif step == 'fast':
            self.searched = self.move['done']
            if not tripped:
                self._finish('not_found', out)
                return
            self.last_trip = self.move['trip']
            self._touch_event(out)
            self._set_pos(pos + cfg['stop'] - self.last_trip)
            self.last_trip = cfg['stop']
            if gate['touches'] == 0:
                self.median = cfg['stop']
            self._retreat(now)    # then the polarity check
        elif step == 'retreat':
            if self.blocked():
                self.fail = 'gate_stuck'
                self._finish('not_found', out)
            elif not self.checked:
                # Away from the gate by 2 x flag width: must read clear the whole way.
                self._search('check', -cfg['dir'], 2 * cfg['clearance'], cfg['fast_rate'],
                             True, now)
            else:
                self._touch(now)
        elif step == 'check':
            if tripped:
                self.fail = 'gate_wide'   # "blocked" far wider than the tab: wrong polarity
                self._finish('not_found', out)
                return
            self.checked = True
            self.check_moved = self.move['done']
            if gate['touches'] == 0:
                self._found()
                self._backoff(now, out)
            else:
                self._move('return', cfg['dir'], self.check_moved, cfg['fast_rate'], now)
        elif step == 'return':
            self._touch(now)
        elif step == 'touch':
            if not tripped:
                self._finish('not_found', out)
                return
            self.last_trip = self.move['trip']
            self._touch_event(out)
            self.touches.append(self.last_trip)
            if len(self.touches) < gate['touches']:
                self._retreat(now)
                return
            ordered = sorted(self.touches)
            self.median = ordered[len(ordered) // 2]
            self.spread = ordered[-1] - ordered[0]
            self._set_pos(pos + cfg['stop'] - self.median)
            if gate['max_spread'] and self.spread > gate['max_spread']:
                self.fail = 'spread'
                self._finish('not_found', out)
                return
            self._found()
            self._backoff(now, out)
        elif step == 'backoff':
            self._finish('arrived', out)

    def _touch(self, now):
        cfg = self.cfg
        self.pass_ = len(self.touches) + 1
        self._search('touch', cfg['dir'], 2 * cfg['retouch'], cfg['rate'], True, now)

    def _retreat(self, now):
        cfg = self.cfg
        past = (round(self.board.pos[self.joint]) - self.last_trip) * cfg['dir']
        self._move('retreat', -cfg['dir'], max(past, 0) + cfg['retouch'], cfg['fast_rate'], now)

    def _backoff(self, now, out):
        """To exactly stop - dir x backoff."""
        cfg = self.cfg
        delta = cfg['stop'] - cfg['dir'] * cfg['backoff'] - round(self.board.pos[self.joint])
        if delta:
            self._move('backoff', 1 if delta > 0 else -1, abs(delta), cfg['rate'], now)
        else:
            self._finish('arrived', out)

    def _touch_event(self, out):
        if self.trace:
            out.append(p.format_event(p.TOUCH, **{'pass': self.pass_}, pos=self.last_trip,
                                      how='gate'))


def new_rng(seed=None):
    return random.Random(seed)
