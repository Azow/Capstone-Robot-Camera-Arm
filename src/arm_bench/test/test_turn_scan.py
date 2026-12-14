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


@pytest.mark.parametrize('blocked', [1, 0])
def test_both_ways_give_the_turn_and_the_tab(blocked):
    # Forward (+) from just before edge A at 100: A at 100, 100 + TURN, ...; the tab spans
    # 100..1100, so coming back (-) its first edge (B) is at 1100.
    fwd = _readings(0, 2 * TURN + 3000, 14, 100, blocked)
    back = _readings(2 * TURN + 3000, -2000, 14, 100, blocked)
    r = turn_scan.analyze(fwd, back, blocked, turns=2)
    assert not r.problem and r.found == (3, 3)
    assert all(abs(t - TURN) <= 14 for t in r.turns), r.turns
    assert len(r.forward) == len(r.backward) == 2
    assert r.gap == pytest.approx(TAB, abs=14)          # A to B: the tab (no slack here)
    assert r.spread <= 28


def test_too_few_edges_is_a_problem():
    fwd = _readings(0, TURN // 2, 14, 100)
    back = _readings(TURN // 2, -2000, 14, 100)
    r = turn_scan.analyze(fwd, back, 1, turns=1)
    assert r.found == (1, 1) and 'wanted 2' in r.problem
    assert not turn_scan.to_result(None, r).values


def test_to_result_gives_steps_per_unit_with_the_yaml_sign():
    yaw = [j for j in load_config(CONFIG).joints if j.name == 'YAW'][0]
    r = turn_scan.TurnResult(forward=[44300], backward=[44310])
    out = turn_scan.to_result(yaw, r)
    spu = out.values[('steps_per_unit',)]
    assert spu == pytest.approx(44305 / (2 * math.pi), abs=1e-3)
    assert math.copysign(1, spu) == math.copysign(1, yaw.steps_per_unit)
    assert 'spread 10' in out.notes[('steps_per_unit',)]
