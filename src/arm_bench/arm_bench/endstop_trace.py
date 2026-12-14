"""The Home & offset tab's endstop graph (endstop_plot.py draws it): every joint's endstop pin
level over the last WINDOW_S seconds, shown while a gate joint (D-40) is picked, to check
each gate's polarity (gate_blocked_reads) and see it trip.

Where the levels come from:
  - STATUS's stops= (bench build, firmware with it): every poll, also while moving or homing.
  - Otherwise ENDSTOPS every ENDSTOPS_PERIOD_S, which the board answers only while IDLE: the
    graph then has gaps during moves.
"""

import time
from collections import deque

from arm_bridge import protocol as p

WINDOW_S = 20.0           # seconds of history shown
ENDSTOPS_PERIOD_S = 0.2   # the ENDSTOPS fallback's poll period

SOURCE_STATUS = 'status'
SOURCE_ENDSTOPS = 'endstops'


class EndstopTrace:
    """tick() from the window's timer while the graph is shown."""

    def __init__(self, bench, clock=time.monotonic):
        self.bench = bench
        self.clock = clock
        self.samples = deque()     # (t, [level per joint, board order] or None: unknown)
        self.source = None         # SOURCE_STATUS, SOURCE_ENDSTOPS or None (nothing read)
        self._next_poll = 0.0
        self._last = None          # the ENDSTOPS fallback's last levels

    def clear(self):
        self.samples.clear()

    def tick(self):
        now = self.clock()
        self.samples.append((now, self._levels(now)))
        while self.samples and self.samples[0][0] < now - WINDOW_S:
            self.samples.popleft()

    def latest(self):
        """The newest levels, or None."""
        for _, levels in reversed(self.samples):
            if levels is not None:
                return levels
        return None

    def _levels(self, now):
        b = self.bench
        if not b.connected:
            self.source = None
            self._last = None
            return None
        stops = b.board.get('stops')
        if stops:
            self.source = SOURCE_STATUS
            return p.parse_positions(stops)
        self.source = SOURCE_ENDSTOPS
        if b.moving or b.board.get('state') != p.IDLE:
            self._last = None
            return None                # ENDSTOPS is refused unless IDLE
        if now < self._next_poll:
            return self._last
        self._next_poll = now + ENDSTOPS_PERIOD_S
        reply = b._request('ENDSTOPS')
        if reply is None or not reply.ok or not all(n in reply.values for n in p.JOINTS):
            self._last = None          # before the driver table: by STOP_n, not by joint
        else:
            self._last = [int(reply.values[n]) for n in p.JOINTS]
        return self._last
