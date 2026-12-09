"""The fake board's stall homing (D-38, D-36): HOME's whole sequence and the bench SGSCAN.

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
        """True steps left to the stop in `direction` (None: no stop that way)."""
        d = (self.stop_true - self._true()) * direction
        return d if direction == self.cfg['dir'] else None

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
        if self.cfg['backoff']:
            self._start('backoff', -self.cfg['dir'], self.cfg['backoff'], True,
                        self.cfg['rate'], now)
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
        reason = self.fail or ('no_stall' if result == 'not_found' else None)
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


def new_rng(seed=None):
    return random.Random(seed)
