"""The turn scan's edge finding and turn math (turn_scan.py); the run itself is in
test_home_offset.py against the fake board."""

import math
from pathlib import Path

import pytest

from arm_bridge.planner import load_config

from arm_bench import turn_scan

CONFIG = Path(__file__).resolve().parents[2] / 'arm_config' / 'config' / 'arm.yaml'

TURN = 44320       # steps per turn
TAB = 1000         # the tab blocks the gate this many steps


def _readings(start, stop, every, tab_at, blocked=1):
    """Readings every `every` steps from start to stop over a gate blocked from each tab_at
    (mod TURN) for TAB steps."""
    out = []
    step = every if stop > start else -every
    for pos in range(start, stop, step):
        on_tab = (pos - tab_at) % TURN < TAB
        out.append((pos, blocked if on_tab else 1 - blocked))
    return out


def test_edges_are_halfway_between_readings():
    samples = [(0, 0), (10, 0), (20, 1), (30, 1), (40, 0)]
    assert turn_scan.edges(samples, blocked=1) == [(15.0, 'block'), (35.0, 'open')]
    assert turn_scan.edges(samples, blocked=0) == [(15.0, 'open'), (35.0, 'block')]


def test_blocks_are_the_blocking_edges():
    samples = [(0, 0), (10, 0), (20, 1), (30, 1), (40, 0), (50, 1)]
    assert turn_scan.blocks(samples, blocked=1) == [15.0, 45.0]


def _legs(x, way, a=100, b=1100, turn=TURN, zone=1200, over=1800):
    return turn_scan.rotation_legs(x, way, a, b, turn, zone, over)


def test_counterclockwise_rotation_after_the_find():
    # The find went + through the tab (A at 100, B at 1100) and stopped past it at 3000:
    # back (-) slow through B and the tab, fast round, slow 1200 before B a turn back,
    # through it and the tab, and on past.
    legs = _legs(3000, -1)
    assert legs == [(1100 + 1200, 'fast'), (1100 - 1000 - 1800, 'slow'),
                    (1100 - TURN + 1200, 'fast'), (1100 - TURN - 1000 - 1800, 'slow')]


def test_clockwise_rotation_starts_slow_when_the_edge_is_close():
    # Just behind an edge A (a turn back from 100): the first leg is already slow.
    x = 100 - TURN - 1000
    legs = _legs(x, 1)
    first = 100 - TURN
    assert legs == [(first + 1000 + 1800, 'slow'), (first + TURN - 1200, 'fast'),
                    (first + TURN + 1000 + 1800, 'slow')]


def test_rotation_fast_legs_never_cross_a_blocking_edge():
    for x, way in ((3000, -1), (-TURN + 500, 1), (20000, 1), (20000, -1)):
        here = x
        for target, kind in _legs(x, way):
            lo, hi = sorted((here, target))
            # Going +, the gate blocks at edge A (100 + n turns); going -, at B (1100 + ...).
            base = 100 if way > 0 else 1100
            crossed = [base + n * TURN for n in range(-3, 4) if lo < base + n * TURN < hi]
            assert kind == 'slow' or not crossed, (x, way, here, target)
            here = target


def test_tab_gap_pairs_each_a_with_its_b():
    a = [100, 100 + TURN]
    b = [1100, 1110 + TURN, 1100 - TURN // 2 + 1]   # the last: no A near it
    assert turn_scan.tab_gap(a, b, TURN) == pytest.approx((1010 + 1000) / 2)
    assert turn_scan.tab_gap([], b, TURN) is None


def test_no_turns_is_a_problem():
    r = turn_scan.TurnResult(problem='turn 1: the gate blocked 1 times, wanted 2')
    assert not turn_scan.to_result(None, r).values


def test_to_result_gives_steps_per_unit_with_the_yaml_sign():
    yaw = [j for j in load_config(CONFIG).joints if j.name == 'YAW'][0]
    r = turn_scan.TurnResult(forward=[44300], backward=[44310])
    out = turn_scan.to_result(yaw, r)
    spu = out.values[('steps_per_unit',)]
    assert spu == pytest.approx(44305 / (2 * math.pi), abs=1e-3)
    assert math.copysign(1, spu) == math.copysign(1, yaw.steps_per_unit)
    assert 'spread 10' in out.notes[('steps_per_unit',)]
