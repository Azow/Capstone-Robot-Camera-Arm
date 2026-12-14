"""The Home & offset tab's endstop graph data: STATUS stops= when the board sends it, else
ENDSTOPS while idle, rate limited, with gaps while moving."""

from types import SimpleNamespace

from arm_bridge import protocol as p

from arm_bench.endstop_trace import (ENDSTOPS_PERIOD_S, SOURCE_ENDSTOPS, SOURCE_STATUS,
                                     WINDOW_S, EndstopTrace)


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class FakeBench:
    def __init__(self, board):
        self.connected = True
        self.moving = False
        self.board = board
        self.requests = []
        self.endstops = {n: '1' for n in p.JOINTS}

    def _request(self, *request):
        self.requests.append(request)
        return SimpleNamespace(ok=True, values=dict(self.endstops))


def test_status_stops_every_tick_even_while_moving():
    b = FakeBench({'state': p.RUNNING, 'stops': '1,1,1,0,1,1'})
    b.moving = True
    clock = Clock()
    t = EndstopTrace(b, clock)
    t.tick()
    assert t.source == SOURCE_STATUS and t.latest() == [1, 1, 1, 0, 1, 1]
    assert not b.requests
    b.board['stops'] = '1,1,1,1,1,1'
    clock.t += 0.02
    t.tick()
    assert t.latest()[3] == 1 and len(t.samples) == 2


def test_endstops_fallback_is_rate_limited_and_gaps_while_moving():
    b = FakeBench({'state': p.IDLE})
    clock = Clock()
    t = EndstopTrace(b, clock)
    t.tick()
    assert t.source == SOURCE_ENDSTOPS and t.latest() == [1] * 6 and len(b.requests) == 1
    b.endstops['YAW'] = '0'
    clock.t += ENDSTOPS_PERIOD_S / 2
    t.tick()                                   # too soon: the last reading again
    assert len(b.requests) == 1 and t.samples[-1][1] == [1] * 6
    clock.t += ENDSTOPS_PERIOD_S
    t.tick()
    assert len(b.requests) == 2 and t.latest()[p.JOINTS.index('YAW')] == 0
    b.moving = True
    b.board['state'] = p.RUNNING
    clock.t += 1.0
    t.tick()                                   # ENDSTOPS is refused unless IDLE: a gap
    assert t.samples[-1][1] is None and len(b.requests) == 2


def test_old_samples_drop_out_and_disconnect_is_a_gap():
    b = FakeBench({'state': p.IDLE, 'stops': '1,1,1,1,1,1'})
    clock = Clock()
    t = EndstopTrace(b, clock)
    t.tick()
    clock.t += WINDOW_S + 1
    b.connected = False
    t.tick()
    assert len(t.samples) == 1 and t.samples[0][1] is None and t.source is None
