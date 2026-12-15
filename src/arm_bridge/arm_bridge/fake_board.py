"""A pretend Octopus board: speaks the serial protocol on a pseudo-terminal.

Lets arm_bridge (and RViz) run with no hardware. The simulation follows the
protocol spec (docs/control_system_decisions.md, section 4): the queue, limits,
GO/END, STOP with a ramp-down, the watchdog, and HOMECFG/HOME (stall homing, D-38): each
homed joint has a pretend hard stop at its HOMECFG stop_pos, taking the board's counted
position as the truth, and moves at the homing rate without ramps. A joint with HOMEGATE
(D-40) has a pretend optical gate instead: a tab that blocks it from stop_pos for
`gate_width` steps in the homing direction, read with the pretend sensor's polarity
`gate_level` (fake_homing.GateSim).
Optionally (`far_stops`, `gate_periods`; the command line sets them from arm.yaml with
pretend_world) a stall joint also has a hard stop at the other end of its travel, and a gate
joint's tab comes round again every turn, so arm_bench's calibration (calibrate.py) can
drive stop to stop and measure a full turn.
It does not simulate missed steps, endstops (other than HOMEGATE's gates) or the drivers,
except for the bench build's
STALLSEEK (arm_bench's focus stall test): a pretend lens whose focus ring has hard stops
FAKE_LENS_SPAN steps apart, with made-up StallGuard readings.

Run it, then point arm_bridge's `port` parameter at the link it prints:

    ros2 run arm_bridge fake_board --link /tmp/fake_octopus

It can also be driven by hand: `picocom /tmp/fake_octopus`, then type `HELLO`.

It speaks protocol v3 (firmware/arm_firmware_v3): nothing moves until a driver table is
committed (DRIVER ..., COMMIT n).
"""

import argparse
import math
import os
import random
import select
import sys
import time
import tty
from collections import deque

from arm_bridge import protocol as p
from arm_bridge.fake_homing import GateSim, HomingSim, gate_pin, new_rng

FIRMWARE = 'fake-0.10'   # in step with the real sketch's version

# The pretend lens for STALLSEEK: the ring's two hard stops are this many steps apart, a
# little short of what arm_config's arm.yaml predicts (300 deg x 916.73 = 4800), so the test
# has something
# to find. The ring starts at the close-focus stop (FAKE_LENS_SPAN), where you'd put it by hand.
FAKE_LENS_SPAN = 4650
FOCUS = p.JOINTS.index('FOCUS')
MAX_CURRENT = {'5160': 2400, '2209': 1750}   # mA, as the v3 sketch's COMMIT checks
STALL_IGNORE = 0.1               # s, as the sketch
STALL_SAMPLE = 0.025             # s


class BoardSim:
    """The board's logic, with time passed in, so tests can run it without waiting."""

    def __init__(self, queue_size=64, max_rate=40000, watchdog=0.25, ramp_time=0.1,
                 home_speedup=1.0, seed=None, gate_level=1, gate_width=None, far_stops=None,
                 gate_periods=None):
        """home_speedup: homing moves run this many times faster than their rate (tests).
        seed: for the made-up StallGuard noise (tests). gate_level: what a pretend gate's pin
        reads with its tab in it (the real part's polarity; HOMEGATE's blocked may differ).
        gate_width: steps the tab blocks the gate for (default: half HOMECFG's clearance).
        far_stops: joint index -> true step position of a hard stop on the side away from
        the homing stop (default: none, the joint moves freely that way). gate_periods: joint
        index -> true steps per turn: the gate's tab comes round again (default: one tab)."""
        self.far_stops = dict(far_stops or {})
        self.gate_periods = dict(gate_periods or {})
        self.gate_level = gate_level
        self.gate_width = gate_width
        self.pending = []                    # DRIVER rows since HELLO or COMMIT
        self.drivers = None                  # the committed table: (name, joint, ...)
        self.queue_size = queue_size
        self.max_rate = max_rate
        self.watchdog = watchdog
        self.ramp_time = ramp_time
        self.home_speedup = home_speedup

        self.state = p.IDLE
        self.known = [False] * len(p.JOINTS)   # position known (HOME or SETPOS)
        self.found = [False] * len(p.JOINTS)   # position from HOME, since last lost
        self.home_cfg = {}                     # joint index -> HOMECFG values (dict)
        self.home_sg = {}                      # joint index -> HOMESG values (dict)
        self.home_gate = {}                    # joint index -> HOMEGATE values (dict)
        self.true_off = [0.0] * len(p.JOINTS)  # pretend truth - counted position (slips)
        self.rng = new_rng(seed)
        self.enabled = False
        self.power = [False] * len(p.JOINTS)   # per joint (bench build: ENABLE <joint>)
        self.limits = {}                     # joint index -> (min, max, max_rate)
        self.pos = [0.0] * len(p.JOINTS)     # steps; float while moving
        self.queue = deque()                 # (seq, dur_s, targets)
        self.ended = False
        self.segment = None                  # (seq, start, targets, t_start, dur) playing now
        self.ramp = None                     # (start, velocity, t_start, event) when ramping down
        self.home_move = None                # the HomingSim going (HOME or SGSCAN)
        self.last_rx = 0.0
        self._seq = 0
        self.lens = float(FAKE_LENS_SPAN)   # STALLSEEK's ring: steps from the infinity stop
        self._lens_ref = 0.0                # FOCUS position the ring last followed
        self.seek = None                    # STALLSEEK in progress (dict)

    # ----- requests ----------------------------------------------------------

    def handle(self, line, now):
        """Run one request line. Returns the lines to send back."""
        self.last_rx = now
        parsed = p.parse_request(line)
        if parsed is None:
            return []
        before = []
        if self.seek:   # any input aborts STALLSEEK, then the line runs as usual
            before = self._finish_seek(now, 'aborted')
        seq, command, args = parsed
        if command.upper() == 'STALLSEEK':
            return before + self._start_seek(seq, args, now)
        self._seq = 0 if seq == '-' else int(seq)   # recorded with a SEG, for STATUS
        out = []
        try:
            values = getattr(self, f'_cmd_{command.lower()}', self._cmd_unknown)(args, now, out)
            reply = p.format_ok(seq, self._free(), **(values or {}))
        except _Refused as e:
            reply = p.format_err(seq, e.code, self._free(), e.message)
        return before + [reply] + out

    def _free(self):
        return self.queue_size - len(self.queue)

    def _cmd_unknown(self, args, now, out):
        raise _Refused(p.BAD_CMD, 'unknown command')

    def _cmd_ping(self, args, now, out):
        pass

    def _cmd_info(self, args, now, out):
        return {'firmware': FIRMWARE}

    @property
    def homed(self):
        return all(self.known)

    def forget(self):
        self.known = [False] * len(p.JOINTS)
        self.found = [False] * len(p.JOINTS)

    def _cmd_hello(self, args, now, out):
        self._halt()
        self.limits = {}
        self.home_cfg = {}
        self.home_sg = {}
        self.home_gate = {}
        if self.state != p.FAULT:
            self.state = p.IDLE
        self.pending = []    # an uncommitted table; a committed one stays
        return {'proto': p.PROTOCOL_VERSION, 'fw': FIRMWARE, 'queue': self.queue_size,
                'max_rate': self.max_rate, 'max_spin_rate': 20000,
                'watchdog_ms': round(self.watchdog * 1000), 'min_seg_us': p.MIN_SEGMENT_US,
                'max_seg_us': p.MAX_SEGMENT_US, 'min_stall_ma': 50,
                'configured': int(self.configured), 'homing': 'stall,gate',
                'joints': ','.join(p.JOINTS)}

    def _cmd_driver(self, args, now, out):
        self._need_state(p.IDLE, p.FAULT)
        usage = 'DRIVER <name> <joint> <slot> <5160|2209> <invert 0|1> <current_ma> <usteps>'
        if len(args) != 7 or args[1].upper() not in p.JOINTS:
            raise _Refused(p.BAD_ARGS, usage)
        name, joint, kind = args[0].upper(), args[1].upper(), args[3].upper().replace('TMC', '')
        slot, invert, current, microsteps = _ints([args[2]] + args[4:])
        if not (0 < len(name) < 8 and name.isalnum()):
            raise _Refused(p.BAD_ARGS, 'name: 1..7 letters or digits')
        if kind not in MAX_CURRENT:
            raise _Refused(p.BAD_ARGS, 'type: 5160 or 2209')
        if not 0 <= slot <= 7 or invert not in (0, 1):
            raise _Refused(p.BAD_ARGS, 'slot 0..7, invert 0 or 1')
        if not 50 <= current <= MAX_CURRENT[kind]:
            raise _Refused(p.BAD_ARGS, f'current 50..{MAX_CURRENT[kind]} mA for this driver')
        if not (1 <= microsteps <= 256 and microsteps & (microsteps - 1) == 0):
            raise _Refused(p.BAD_ARGS, 'microsteps: a power of two 1..256')
        if len(self.pending) == 8:
            raise _Refused(p.BAD_ARGS, 'at most 8 drivers; HELLO starts a new table')
        self.pending.append((name, joint, slot, kind, invert, current, microsteps))

    def _cmd_commit(self, args, now, out):
        self._need_state(p.IDLE, p.FAULT)
        if len(args) != 1:
            raise _Refused(p.BAD_ARGS, 'COMMIT <driver count>')
        (count,) = _ints(args)
        table, self.pending = self.pending, []
        if count != len(table):
            raise _Refused(p.BAD_ARGS, f'count {count}, but {len(table)} DRIVER lines since HELLO')
        problem = _check_table(table)
        if problem:
            raise _Refused(p.BAD_ARGS, problem)
        if self.configured and table != self.drivers:
            raise _Refused(p.BAD_STATE, 'driver table differs; reset the board')
        self.drivers = table
        return {'drivers': len(table)}

    def _cmd_limits(self, args, now, out):
        self._need_configured()
        self._need_state(p.IDLE, p.FAULT)
        if len(args) != 4 or args[0].upper() not in p.JOINTS:
            raise _Refused(p.BAD_ARGS, 'LIMITS <joint> <min> <max> <max_rate>')
        lo, hi, rate = _ints(args[1:])
        if lo > hi or not 0 < rate <= self.max_rate:
            raise _Refused(p.BAD_ARGS, f'need min <= max and 0 < max_rate <= {self.max_rate}')
        self.limits[p.JOINTS.index(args[0].upper())] = (lo, hi, rate)

    def _cmd_enable(self, args, now, out):
        self._need_configured()
        self._need_state(p.IDLE, p.FAULT)
        self._switch(args, True, 'ENABLE')

    def _cmd_disable(self, args, now, out):
        self._need_state(p.IDLE, p.FAULT)
        self._switch(args, False, 'DISABLE')
        if not args:
            self.forget()

    def _switch(self, args, on, command):
        """All joints, or (bench build) only the joints named; homed is left alone."""
        names = [a.upper() for a in args] or list(p.JOINTS)
        if any(n not in p.JOINTS for n in names):
            raise _Refused(p.BAD_ARGS, f'{command} [joint ...]')
        for n in names:
            self.power[p.JOINTS.index(n)] = on
        self.enabled = any(self.power)

    # ----- stall homing (D-38, D-36): fake_homing.py runs the sequence -----------

    def joint_rows(self, joint):
        return [row for row in self.drivers or () if row[1] == p.JOINTS[joint]]

    def joint_driver_kind(self, joint):
        return self.joint_rows(joint)[0][3]

    def joint_microsteps(self, joint):
        return self.joint_rows(joint)[0][6]

    def joint_driver_count(self, joint):
        return len(self.joint_rows(joint))

    def _homing_kind(self, joint):
        """'5160' or '2209' if stall homing can use the joint's drivers, else refuse."""
        rows = self.joint_rows(joint)
        kinds = {row[3] for row in rows}
        if kinds == {'5160'} or (kinds == {'2209'} and len(rows) == 1):
            return kinds.pop()
        raise _Refused(p.BAD_ARGS, 'stall homing needs TMC5160 drivers or one TMC2209')

    def _check_sg(self, joint, sgt, current):
        kind = self._homing_kind(joint)
        if kind == '5160' and not -64 <= sgt <= 63:
            raise _Refused(p.BAD_ARGS, 'sgt -64..63 (TMC5160 SGT)')
        if kind == '2209' and not 0 <= sgt <= 255:
            raise _Refused(p.BAD_ARGS, 'sgt 0..255 (TMC2209 SGTHRS)')
        run = self.joint_rows(joint)[0][5]
        if not 50 <= current <= run:
            raise _Refused(p.BAD_ARGS, f'current 50..{run} mA (up to the run current)')

    def _joint_arg(self, args, count, usage):
        if len(args) != count or args[0].upper() not in p.JOINTS:
            raise _Refused(p.BAD_ARGS, usage)
        return p.JOINTS.index(args[0].upper())

    def _cmd_homecfg(self, args, now, out):
        self._need_configured()
        self._need_state(p.IDLE, p.FAULT)
        joint = self._joint_arg(args, 10, 'HOMECFG <joint> <dir> <rate> <fast_rate> <accel> '
                                '<search> <stop_pos> <backoff> <clearance> <retouch>')
        direction, rate, fast, accel, search, stop, backoff, clearance, retouch = _ints(args[1:])
        if (direction not in (1, -1) or not 0 < rate <= 20000 or not 0 < fast <= 20000
                or not 0 < accel <= 1000000 or search <= 0 or min(backoff, clearance,
                                                                  retouch) < 0):
            raise _Refused(p.BAD_ARGS, 'dir +-1, rates 1..20000, accel 1..1000000, search > 0, '
                           'backoff/clearance/retouch >= 0')
        self.home_cfg[joint] = dict(dir=direction, rate=rate, fast_rate=fast, search=search,
                                    stop=stop, backoff=backoff, clearance=clearance,
                                    retouch=retouch, accel=accel)

    def _cmd_homesg(self, args, now, out):
        self._need_configured()
        self._need_state(p.IDLE, p.FAULT)
        joint = self._joint_arg(args, 9, 'HOMESG <joint> <sgt> <current_ma> <drop_pct> '
                                '<filter> <confirm> <learn> <touches> <max_spread>')
        sgt, current, drop, filt, confirm, learn, touches, spread = _ints(args[1:])
        self._check_sg(joint, sgt, current)
        if (not 0 <= drop <= 90 or not 1 <= filt <= 8 or not 1 <= confirm <= 8
                or not 1 <= learn <= 64 or not 0 <= touches <= 5 or spread < 0):
            raise _Refused(p.BAD_ARGS, 'drop_pct 0..90, filter 1..8, confirm 1..8, learn '
                           '1..64, touches 0..5, max_spread >= 0')
        self.home_sg[joint] = dict(sgt=sgt, current=current, drop=drop, filter=filt,
                                   confirm=confirm, learn=learn, touches=touches,
                                   max_spread=spread)
        self.home_gate.pop(joint, None)   # the last of HOMESG/HOMEGATE decides the method

    def _cmd_homegate(self, args, now, out):
        """HOMEGATE <joint> <blocked 0|1> <touches> <max_spread>: home to an optical gate."""
        self._need_configured()
        self._need_state(p.IDLE, p.FAULT)
        joint = self._joint_arg(args, 4, 'HOMEGATE <joint> <blocked 0|1> <touches> '
                                '<max_spread>')
        blocked, touches, spread = _ints(args[1:])
        if blocked not in (0, 1) or not 0 <= touches <= 5 or spread < 0:
            raise _Refused(p.BAD_ARGS, 'blocked 0 or 1, touches 0..5, max_spread >= 0')
        self.home_gate[joint] = dict(blocked=blocked, touches=touches, max_spread=spread)
        self.home_sg.pop(joint, None)

    def _check_can_home(self, joint):
        if not self.power[joint]:
            raise _Refused(p.DISABLED, f'{p.JOINTS[joint]} is off')

    def _cmd_home(self, args, now, out):
        self._need_configured()
        self._need_state(p.IDLE)
        if not 1 <= len(args) <= 2 or args[0].upper() not in p.JOINTS or (
                len(args) == 2 and args[1].upper() != 'TRACE'):
            raise _Refused(p.BAD_ARGS, 'HOME <joint> [TRACE]')
        joint = p.JOINTS.index(args[0].upper())
        if not self._has_limits():
            raise _Refused(p.NO_LIMITS, 'send LIMITS for every joint first')
        method = self.home_sg.get(joint) or self.home_gate.get(joint)
        if joint not in self.home_cfg or method is None:
            raise _Refused(p.BAD_STATE, f'{p.JOINTS[joint]} needs HOMECFG and HOMESG or '
                           'HOMEGATE')
        if method['touches'] and not self.home_cfg[joint]['retouch']:
            raise _Refused(p.BAD_STATE, 'touches need retouch > 0')
        self._check_can_home(joint)
        self.state = p.HOMING
        if joint in self.home_gate:
            self.home_move = GateSim(self, joint, self.home_cfg[joint], self.home_gate[joint],
                                     now, trace=len(args) == 2)
            return
        self.home_move = HomingSim(self, joint, self.home_cfg[joint], self.home_sg[joint], now,
                                   trace=len(args) == 2)

    def _cmd_sgscan(self, args, now, out):
        """Bench build: a move streaming StallGuard readings (fake_homing.py)."""
        self._need_configured()
        self._need_state(p.IDLE)
        joint = self._joint_arg(args, 7, 'SGSCAN <joint> <steps> <rate> <accel> <current_ma> '
                                '<sgt> <stop 0|1>')
        steps, rate, accel, current, sgt, stop = _ints(args[1:])
        if steps == 0 or not 0 < rate <= 20000 or not 0 < accel <= 1000000 or stop not in (0, 1):
            raise _Refused(p.BAD_ARGS, 'steps != 0, rate 1..20000, accel 1..1000000, stop 0 or 1')
        self._check_sg(joint, sgt, current)
        self._check_can_home(joint)
        # The pretend stop is where HOMECFG put it; without one, the joint moves freely.
        cfg = dict(self.home_cfg.get(joint, {'dir': 1, 'stop': 10 ** 9}), rate=rate)
        sg = dict(sgt=sgt, current=current, drop=0, filter=1, confirm=1, learn=1, touches=0,
                  max_spread=0)
        self.state = p.HOMING
        self.home_move = HomingSim(self, joint, cfg, sg, now, trace=True,
                                   scan=(steps, stop == 1))

    def _update_home(self, now):
        sim = self.home_move
        out = sim.update(now)
        if sim.finished:
            self.home_move = None
        return out

    def _cmd_setpos(self, args, now, out):
        self._need_configured()
        self._need_state(p.IDLE)
        if len(args) != len(p.JOINTS):
            raise _Refused(p.BAD_ARGS, f'SETPOS <{len(p.JOINTS)} positions>')
        steps = _ints(args)
        # A joint HOME found stays found if SETPOS leaves it where it is.
        self.found = [f and k and s == round(v)
                      for f, k, s, v in zip(self.found, self.known, steps, self.pos)]
        # The pretend truth stays where it is: only the count changes.
        self.true_off = [o + v - s for o, v, s in zip(self.true_off, self.pos, steps)]
        self.pos = [float(v) for v in steps]
        self._lens_ref = self.pos[FOCUS]
        self.known = [True] * len(p.JOINTS)

    def _cmd_seg(self, args, now, out):
        self._need_configured()
        self._need_state(p.IDLE, p.RUNNING)
        self._need_ready()
        if len(args) != 1 + len(p.JOINTS):
            raise _Refused(p.BAD_ARGS, f'SEG <dur_us> <{len(p.JOINTS)} targets>')
        dur_us, *targets = _ints(args)
        if not p.MIN_SEGMENT_US <= dur_us <= p.MAX_SEGMENT_US:
            raise _Refused(p.BAD_ARGS, f'dur_us must be {p.MIN_SEGMENT_US}..{p.MAX_SEGMENT_US}')
        if len(self.queue) >= self.queue_size:
            raise _Refused(p.QUEUE_FULL, '')
        prev = self._queue_end()
        for i, (a, b) in enumerate(zip(prev, targets)):
            lo, hi, rate = self.limits[i]
            if not lo <= b <= hi:
                raise _Refused(p.OUT_OF_LIMITS, f'{p.JOINTS[i]} {b} not in [{lo}, {hi}]')
            if b != a and not self.power[i]:
                raise _Refused(p.DISABLED, f'{p.JOINTS[i]} is off')
            if abs(b - a) * 1e6 / dur_us > rate:
                raise _Refused(p.TOO_FAST, f'{p.JOINTS[i]} needs '
                               f'{abs(b - a) * 1e6 / dur_us:.0f} steps/s, max {rate}')
        self.queue.append((self._seq, dur_us / 1e6, targets))

    def _cmd_go(self, args, now, out):
        self._need_configured()
        self._need_state(p.IDLE, p.RUNNING)
        self._need_ready()
        if self.state == p.IDLE:
            if not self.queue:
                raise _Refused(p.BAD_STATE, 'queue is empty')
            self.state = p.RUNNING
            self._next_segment(now)

    def _cmd_end(self, args, now, out):
        self._need_state(p.IDLE, p.RUNNING)
        self.ended = True

    def _cmd_stop(self, args, now, out):
        if self.state == p.RUNNING:
            self._start_ramp(now, p.STOPPED)
        elif self.state == p.HOMING:
            self.home_move.stop_requested = True
            out += self._update_home(now)
        elif self.state == p.IDLE:
            self._halt()
            out.append(p.format_event(p.STOPPED))
        # STOPPING: already ramping, it reports when still. FAULT: nothing moves.

    def _cmd_status(self, args, now, out):
        return {'state': self.state, 'configured': int(self.configured),
                'homed': int(self.homed), 'enabled': int(self.enabled),
                'limits': int(self._has_limits()),
                'pos': p.format_positions(round(v) for v in self.pos),
                'seg': self.segment[0] if self.segment else 0,
                'found': ','.join(str(int(f)) for f in self.found),
                'power': ','.join(str(int(on)) for on in self.power),
                'stops': ','.join(str(gate_pin(self, j)) for j in range(len(p.JOINTS)))}

    def _cmd_clear(self, args, now, out):
        if self.state == p.FAULT:
            self.state = p.IDLE

    # ----- STALLSEEK (bench build) -------------------------------------------

    def _start_seek(self, seq, args, now):
        q = self._free()
        usage = 'STALLSEEK FOCUS <steps> <rate> <sgthrs> <current_ma>'
        if self.state != p.IDLE:
            return [p.format_err(seq, p.BAD_CMD, q, 'unknown command, or not allowed while moving')]
        if not self.configured:
            return [p.format_err(seq, p.NOT_CONFIGURED, q, 'send the driver table first')]
        if len(args) != 5 or args[0].upper() != 'FOCUS':
            return [p.format_err(seq, p.BAD_ARGS, q, f'{usage} (FOCUS only)')]
        try:
            steps, rate, sgthrs, current = (int(a) for a in args[1:])
        except ValueError:
            return [p.format_err(seq, p.BAD_ARGS, q, usage)]
        if (steps == 0 or not 0 < rate <= 20000 or not 0 <= sgthrs <= 255
                or not 50 <= current <= self.focus_run_current()):
            return [p.format_err(seq, p.BAD_ARGS, q, 'bad steps, rate, sgthrs or current')]
        if not self.power[FOCUS]:
            return [p.format_err(seq, p.DISABLED, q, 'ENABLE first')]
        self.seek = {'seq': seq, 'dir': 1 if steps > 0 else -1, 'total': abs(steps),
                     'rate': rate, 'sgthrs': sgthrs, 'current': current, 't0': now,
                     'done': 0, 'next_sample': now, 'sg_min': -1, 'start_pos': self.pos[FOCUS]}
        return []

    def _stall_guard(self, s, at_stop):
        """A made-up SG_RESULT: high while turning freely (lower with less current and at low
        speed), near 0 pushing on a stop."""
        if at_stop:
            return random.randint(0, 12)
        full = self.focus_run_current()
        free = 120 + 0.25 * min(s['rate'], 1200) + 80 * (1 - s['current'] / full)
        return max(0, min(510, round(free + random.gauss(0, 18)
                                     + 15 * math.sin(self.lens / 120))))

    def _update_seek(self, now):
        s = self.seek
        t = now - s['t0']
        done = min(s['total'], int(t * s['rate']))
        out = []
        while s['done'] < done:   # one step at a time: the ring stops at its hard stops
            s['done'] += 1
            self.lens = min(FAKE_LENS_SPAN, max(0.0, self.lens + s['dir']))
            at_stop = self.lens in (0.0, float(FAKE_LENS_SPAN))
            if t > STALL_IGNORE and at_stop and self._stall_guard(s, True) <= 2 * s['sgthrs']:
                return out + self._finish_seek(now, 'stall')
        at_stop = self.lens in (0.0, float(FAKE_LENS_SPAN))
        sg = self._stall_guard(s, at_stop)
        if now >= s['next_sample']:
            s['next_sample'] = now + STALL_SAMPLE
            if t >= STALL_IGNORE and (s['sg_min'] < 0 or sg < s['sg_min']):
                s['sg_min'] = sg
            out.append(f'SG t={round(t * 1000)} steps={s["done"]} sg={sg}\n')
        if t > STALL_IGNORE and sg <= 2 * s['sgthrs']:   # a false trip while turning freely
            return out + self._finish_seek(now, 'stall')
        if s['done'] >= s['total']:
            return out + self._finish_seek(now, 'limit')
        return out

    def _finish_seek(self, now, result):
        s, self.seek = self.seek, None
        moved = s['dir'] * s['done']
        self.pos[FOCUS] = s['start_pos'] + moved
        self._lens_ref = self.pos[FOCUS]
        return [p.format_ok(s['seq'], self._free(), result=result, steps=moved,
                            t_ms=round((now - s['t0']) * 1000), sg_min=s['sg_min'])]

    # ----- checks ------------------------------------------------------------

    @property
    def configured(self):
        return self.drivers is not None

    def _need_configured(self):
        if not self.configured:
            raise _Refused(p.NOT_CONFIGURED, 'send the driver table (DRIVER ..., COMMIT) first')

    def focus_run_current(self):
        """mA: the committed table's FOCUS current; 0 if it has no FOCUS."""
        for row in self.drivers or ():
            if row[1] == 'FOCUS':
                return row[5]
        return 0

    def _need_state(self, *states):
        if self.state not in states:
            raise _Refused(p.BAD_STATE, f'not allowed while {self.state}')

    def _has_limits(self):
        return len(self.limits) == len(p.JOINTS)

    def _need_ready(self):
        if not self._has_limits():
            raise _Refused(p.NO_LIMITS, 'send LIMITS for every joint first')
        if not self.homed:
            raise _Refused(p.NOT_HOMED, 'home first')
        if not self.enabled:
            raise _Refused(p.DISABLED, 'drivers are off')

    def _queue_end(self):
        if self.queue:
            return self.queue[-1][2]
        if self.segment:
            return self.segment[2]
        return [round(v) for v in self.pos]

    # ----- motion ------------------------------------------------------------

    def _halt(self):
        self.queue.clear()
        self.ended = False
        self.segment = None
        self.ramp = None
        self.home_move = None
        if self.state in (p.RUNNING, p.STOPPING, p.HOMING):
            self.state = p.IDLE

    def _next_segment(self, t_start):
        seq, dur, targets = self.queue.popleft()
        self.segment = (seq, list(self.pos), targets, t_start, dur)

    def _start_ramp(self, now, event):
        velocity = [0.0] * len(self.pos)
        if self.segment:
            _, start, targets, _, dur = self.segment
            velocity = [(b - a) / dur for a, b in zip(start, targets)]
        self.queue.clear()
        self.ended = False
        self.segment = None
        self.ramp = (list(self.pos), velocity, now, event)
        self.state = p.STOPPING

    def update(self, now):
        """Advance the simulation to `now`. Returns event lines to send."""
        out = []
        if self.seek:
            return self._update_seek(now)
        self._follow_lens()
        if self.state == p.RUNNING:
            if now - self.last_rx > self.watchdog:
                self._start_ramp(now, p.WATCHDOG)
            else:
                self._play(now, out)
        if self.state == p.STOPPING:
            start, velocity, t0, event = self.ramp
            t = min(now - t0, self.ramp_time)
            for i, (a, v) in enumerate(zip(start, velocity)):
                lo, hi, _ = self.limits.get(i, (-1e18, 1e18, 0))
                self.pos[i] = min(hi, max(lo, a + v * t - v * t * t / (2 * self.ramp_time)))
            if t >= self.ramp_time:
                self.ramp = None
                self.state = p.IDLE
                self.pos = [float(round(v)) for v in self.pos]
                out.append(p.format_event(event))
        if self.state == p.HOMING:   # no watchdog: every homing move ends by itself
            out += self._update_home(now)
        self._follow_lens()
        return out

    def _follow_lens(self):
        """The pretend ring follows ordinary FOCUS moves too, stopping at its hard stops."""
        self.lens = min(FAKE_LENS_SPAN, max(0.0, self.lens + self.pos[FOCUS] - self._lens_ref))
        self._lens_ref = self.pos[FOCUS]

    def _play(self, now, out):
        while self.segment:
            seq, start, targets, t0, dur = self.segment
            elapsed = now - t0
            if elapsed < dur:
                f = elapsed / dur
                self.pos = [a + (b - a) * f for a, b in zip(start, targets)]
                return
            self.pos = [float(v) for v in targets]
            if self.queue:
                self._next_segment(t0 + dur)
            elif self.ended:
                self.segment = None
                self.ended = False
                self.state = p.IDLE
                out.append(p.format_event(p.DONE))
            else:
                # Ran dry: ramp down from the last segment's speed.
                self._start_ramp(now, p.UNDERRUN)
                return


class _Refused(Exception):

    def __init__(self, code, message):
        super().__init__(message)
        self.code = code
        self.message = message


def _check_table(table):
    """The v3 sketch's COMMIT rules: '' if the table is fine, else what's wrong."""
    for i, a in enumerate(table):
        for b in table[:i]:
            if a[2] == b[2]:
                return f'{b[0]} and {a[0]} both on slot {a[2]}'
            if a[0] == b[0]:
                return f'two drivers named {a[0]}'
            if a[1] == b[1] and (a[5], a[6]) != (b[5], b[6]):
                return f'{b[0]} and {a[0]}: same current and microsteps on one joint'
    for joint in p.JOINTS:
        if not any(row[1] == joint for row in table):
            return f'{joint} has no driver'
    return ''


def _ints(args):
    try:
        return [int(a) for a in args]
    except ValueError:
        raise _Refused(p.BAD_ARGS, 'expected whole numbers') from None


# ----- pseudo-terminal server ------------------------------------------------

def serve(link, sim=None, period=0.002):
    sim = sim or BoardSim()
    master, slave = os.openpty()
    tty.setraw(slave)
    slave_name = os.ttyname(slave)
    if os.path.lexists(link):
        os.remove(link)
    os.symlink(slave_name, link)
    print(f'Fake board on {slave_name}, linked as {link}', flush=True)
    buffer = b''
    try:
        while True:
            ready, _, _ = select.select([master], [], [], period)
            now = time.monotonic()
            out = []
            if ready:
                buffer += os.read(master, 4096)
                while b'\n' in buffer:
                    line, buffer = buffer.split(b'\n', 1)
                    text = line.decode('ascii', 'replace').strip()
                    if text:
                        out += sim.handle(text, now)
            out += sim.update(now)
            if out:
                os.write(master, ''.join(out).encode('ascii'))
    finally:
        if os.path.islink(link):
            os.remove(link)


def pretend_world(config):
    """far_stops and gate_periods (BoardSim) from an arm_config: each stall joint gets a
    hard stop a little past its limit on the side away from its homing stop, and each
    continuous gate joint's tab comes round every 2 pi. The truth is arm.yaml's numbers."""
    far_stops, gate_periods = {}, {}
    for j in config.joints:
        if j.name not in p.JOINTS or j.homing is None:
            continue
        i = p.JOINTS.index(j.name)
        spu = abs(j.steps_per_unit)
        if j.homing.method == 'gate':
            if j.continuous:
                gate_periods[i] = round(2 * math.pi * spu)
            continue
        h = j.homing
        lo, hi = j.limit_min, j.limit_max
        other = lo if h.direction > 0 else hi
        pad = 0.02 * (hi - lo)
        far_stops[i] = j.to_steps(other - h.direction * pad)
    return far_stops, gate_periods


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--link', default='/tmp/fake_octopus',
                        help='path of the symlink to the fake serial port')
    parser.add_argument('--config', default=None,
                        help="arm_config's arm.yaml, for the pretend far stops and gate turns "
                             '(default: the installed one; "none": no far stops)')
    # Launched as a ROS node it also gets --ros-args ...; ignore those.
    args, _ = parser.parse_known_args(sys.argv[1:] if argv is None else argv)
    far_stops = gate_periods = None
    if args.config != 'none':
        try:
            import arm_config
            far_stops, gate_periods = pretend_world(arm_config.load(args.config))
        except Exception as e:   # noqa: BLE001 - the fake works without them
            print(f'fake_board: no pretend far stops ({e})', file=sys.stderr)
    try:
        serve(args.link, BoardSim(far_stops=far_stops, gate_periods=gate_periods))
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
