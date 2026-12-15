"""The Home & offset tab: the offset math, its YAML, and home -> jog -> offset -> re-home on the
fake board (the new offset must put 0 where the joint was jogged to)."""

import math
import os
import threading
import time
from dataclasses import replace
from pathlib import Path

import pytest

from arm_bridge import protocol as p
from arm_bridge.fake_board import BoardSim, pretend_world, serve
from arm_bridge.planner import load_config

from arm_bench import calibrate
from arm_bench import turn_scan
from arm_bench.bench import Bench, steps_to_display
from arm_bench.home_offset import HomeOffset

CONFIG = Path(__file__).resolve().parents[2] / 'arm_config' / 'config' / 'arm.yaml'


def _joint(config, name):
    return next(j for j in config.joints if j.name == name)


# ----- the math --------------------------------------------------------------------------

def test_offset_is_the_old_value_minus_the_reading_at_the_origin():
    config = load_config(CONFIG)
    z = _joint(config, 'Z')
    z = replace(z, homing=replace(z.homing, stop_at=0.45))
    # Homed up: the board calls the top 0.45. Jogged down to the true origin it reads 0.30,
    # so the top is really 0.15 above the origin.
    assert calibrate.origin_offset(z, 0.30) == pytest.approx(0.15)
    r = calibrate.offset_result(z, 0.15)
    assert r.values == {('homing', 'stop_at'): 0.15}
    assert '150.0 mm' in r.notes[('homing', 'stop_at')]


def test_continuous_joints_wrap_and_gates_use_gate_at():
    config = load_config(CONFIG)
    theta = _joint(config, 'THETA')
    assert theta.continuous
    assert calibrate.offset_key(theta) == 'gate_at'
    assert calibrate.offset_key(_joint(config, 'R')) == 'stop_at'
    # Gate at 0; jogged 2 turns + 0.5 rad on: the gate is -0.5 rad from the origin.
    got = calibrate.origin_offset(theta, 4 * math.pi + 0.5)
    assert got == pytest.approx(-0.5)


def test_snippet_and_check():
    config = load_config(CONFIG)
    yaw = _joint(config, 'YAW')
    r = calibrate.offset_result(yaw, -0.4)
    text = calibrate.snippet(yaw, r, when='now')
    lines = text.splitlines()
    assert lines[0].startswith('  YAW:')
    assert lines[1] == '    homing:'
    assert lines[2].startswith('      gate_at: -0.40000')
    assert calibrate.check(str(CONFIG), 'YAW', r.values) is None
    # A stop_at that puts the joint's end outside its limits: arm_config says so.
    rr = calibrate.offset_result(_joint(config, 'R'), -0.05)
    assert 'outside the limits' in calibrate.check(str(CONFIG), 'R', rr.values)


def test_pitch_offset_moves_max_with_the_stop():
    # Pitch homes by stall camera-back (camera up): a new stop_at alone would end homing
    # off max, so the offset keeps arm.yaml's max and sets backoff to end homing on it.
    config = load_config(CONFIG)
    pitch = _joint(config, 'PITCH')
    assert calibrate.offset_key(pitch) == 'stop_at'
    r = calibrate.offset_result(pitch, 2.4)
    assert r.values == {('homing', 'stop_at'): 2.4,
                        ('homing', 'backoff'): pytest.approx(2.4 - pitch.limit_max)}
    text = calibrate.snippet(pitch, r, when='now')
    assert '    max:' not in text and '      stop_at: 2.40000' in text
    assert f'      backoff: {2.4 - pitch.limit_max:.5f}' in text
    assert calibrate.check(str(CONFIG), 'PITCH', r.values) is None
    # A stop inside max: max moves to where homing ends, backoff inside the stop.
    r = calibrate.offset_result(pitch, 0.5)
    assert r.values[('max',)] == pytest.approx(0.5 - pitch.homing.backoff)
    assert ('homing', 'backoff') not in r.values


# ----- against the fake board ------------------------------------------------------------

@pytest.fixture
def bench(tmp_path):
    link = str(tmp_path / 'octopus')
    config = load_config(CONFIG)
    far_stops, gate_periods = pretend_world(config)
    sim = BoardSim(home_speedup=40, seed=7, far_stops=far_stops, gate_periods=gate_periods)
    threading.Thread(target=serve, args=(link, sim), daemon=True).start()
    for _ in range(300):
        if os.path.exists(link):
            break
        time.sleep(0.01)
    b = Bench(config, link, str(tmp_path / 'ranges.yaml'), str(tmp_path / 'results.csv'),
              log=lambda m: None)
    assert b.connect(link)
    assert b.enable_all()[0]
    yield b, sim
    b.disconnect()


def _wait(b, ho, timeout=60.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        b.poll()
        ho.tick()
        if not ho.busy and not b.moving:
            return
        time.sleep(0.005)
    raise AssertionError(f'timed out: {ho.message!r}')


def _index(b, name):
    return [j.name for j in b.config.joints].index(name)


@pytest.mark.parametrize('name, jog', [('THETA', 30.0), ('Z', -120.0)])
def test_home_jog_offset_then_rehome_lands_on_the_origin(bench, name, jog):
    b, sim = bench
    i = _index(b, name)
    ho = HomeOffset(b)
    assert not ho.jog(i, 1.0)[0]                       # not before homing
    assert ho.home(i)[0]
    _wait(b, ho)
    assert i in ho.homed, ho.message
    assert b.position_known(i)
    j = ho.joint(i)
    # Homing ends at stop_at - direction x backoff.
    assert ho.reading(i) == pytest.approx(j.homing.end, abs=2 / abs(j.steps_per_unit))
    assert ho.jog(i, jog)[0]                           # "jog to the origin"
    _wait(b, ho)
    # The fake board puts its pretend stop/gate at HOMECFG's stop_pos: measure from there.
    old_stop = j.to_steps(j.homing.stop_at)
    from_stop = b.steps[i] + sim.true_off[i] - old_stop
    assert ho.freeze(i)[0]
    offset = ho.frozen[i]
    assert offset == pytest.approx(j.homing.stop_at - ho.reading(i))
    assert ho.result(i).values == {('homing', calibrate.offset_key(j)): round(offset, 5)}

    # Paste + restart, as a HOME with the new value, then Go to origin (0). The pretend
    # stop/gate moves with stop_pos: move the pretend world with it (the joint too), so the
    # real stop stays where it was relative to the joint.
    new_stop = j.to_steps(offset)
    sim.true_off[i] += new_stop - old_stop
    if i in sim.far_stops:                             # the far stop is part of that world
        sim.far_stops[i] += new_stop - old_stop
    ok, message = b.home_trace(i, {'stop_at': offset})
    assert ok, message
    end = time.monotonic() + 60
    while not b.tune_run.finished and time.monotonic() < end:
        b.poll()
        time.sleep(0.005)
    assert b.tune_run.result.name == p.HOMED, (b.tune_run.result.values, b.bridge.message)
    ho.tick()
    assert i not in ho.homed                           # another HOME: its count is not ours
    speed, accel = b.jog_defaults(i)
    assert b.move_to(i, b.config.joints[i].to_steps(0.0), speed, accel)[0]
    _wait(b, ho)
    # 0 is now where the joint was jogged to: the same distance from the stop/gate. A stall
    # is seen once per full step, so a stall joint lands within one full step of it.
    tolerance = 3 if j.homing.method == 'gate' else j.microsteps + 3
    assert abs((b.steps[i] + sim.true_off[i] - new_stop) - from_stop) <= tolerance
    b.reset_homing(i)


def test_double_home_finds_both_z_stops(bench):
    b, sim = bench
    i = _index(b, 'Z')
    j = b.arm_config.joints[i]
    ho = HomeOffset(b)
    assert not ho.double_home(_index(b, 'R'))[0]          # Z and FOCUS only
    assert ho.double_home(i)[0]
    _wait(b, ho)
    assert not ho.failed, ho.message
    bounds = ho.bounds[i]
    assert bounds.top == j.homing.stop_at
    # The pretend bottom stop (pretend_world): 2% of the range under min, in true steps.
    bottom = j.to_units(sim.far_stops[i] - sim.true_off[i])
    full_step = j.microsteps / abs(j.steps_per_unit)
    assert bounds.bottom == pytest.approx(bottom, abs=2 * full_step)
    assert bounds.travel == pytest.approx(j.homing.stop_at - bottom, abs=2 * full_step)
    # Left at the bottom, its count still HOME's: the reading there is the bottom, and Use
    # this as the origin gives the travel as stop_at.
    assert i in ho.homed and b.position_known(i)
    assert ho.reading(i) == pytest.approx(bounds.bottom, abs=1e-9)
    assert ho.offset(i) == pytest.approx(bounds.travel)
    assert 'travel' in ho.message


def test_double_home_finds_both_focus_stops_by_two_homes(bench):
    # Focus (TMC2209, sgt 0): the far half is a second HOME the other way (arm.yaml's homing
    # reversed), put back into the first HOME's count. The pretend board puts a HOME's stop
    # at its stop_pos: here the far limit, where _home_far() says the far stop is.
    b, sim = bench
    i = _index(b, 'FOCUS')
    j = b.arm_config.joints[i]
    # Its pretend far stop (pretend_world) sits just past the far limit, on the side the
    # pretend board calls "away from the homing stop": with the HOME reversed it would be
    # behind the joint as it backs off. Leave only the HOME's own stop.
    sim.far_stops.pop(i)
    ho = HomeOffset(b)
    assert ho.double_home(i)[0]
    _wait(b, ho)
    assert not ho.failed, ho.message
    bounds = ho.bounds[i]
    full_step = j.microsteps / abs(j.steps_per_unit)
    assert bounds.top == j.homing.stop_at == 0.0                 # the infinity stop
    # The pretend StallGuard reading sags a few full steps before each stop, so both stalls
    # come a little early (as in test_calibrate's far stop): within a few percent.
    assert bounds.bottom == pytest.approx(j.limit_max, rel=3e-2)
    assert bounds.travel == pytest.approx(bounds.bottom - bounds.top)
    assert 'travel' in ho.message and 'throw_deg' in ho.message
    # Its count is still the first HOME's: it ended backoff short of the far stop.
    assert i in ho.homed and b.position_known(i)
    assert ho.reading(i) == pytest.approx(bounds.bottom - j.homing.backoff, abs=full_step)
    # arm.yaml's homing is back on the board (direction -1: the infinity stop).
    assert sim.home_cfg[i]['dir'] == calibrate.board_dir(j)
    assert sim.home_cfg[i]['stop'] == j.to_steps(j.homing.stop_at)


@pytest.mark.parametrize('turns, home_first', [(3, True), (1, False)])
def test_turn_scan_of_yaw_gives_steps_per_unit(bench, monkeypatch, turns, home_first):
    b, sim = bench
    i = _index(b, 'YAW')
    j = b.arm_config.joints[i]
    # The fake board moves in real time: slow legs at 1.5 rad/s (fast 3), not the homing
    # speed.
    slow = steps_to_display(j, 1.5 * abs(j.steps_per_unit))
    monkeypatch.setattr(turn_scan.TurnScan, '_speed', lambda self: (slow, 4 * slow))
    ho = HomeOffset(b)
    if home_first:
        assert ho.home(i)[0]
        _wait(b, ho)
        assert i in ho.homed
    else:
        sim.pos[i] += 5000                                  # anywhere: no HOME needed
        b.bridge._read_status()
    start = b.steps[i]
    moves = []
    real_move_legs = b.move_legs
    monkeypatch.setattr(b, 'move_legs', lambda *a: moves.append(a[1]) or real_move_legs(*a))
    assert not ho.measure_turns(_index(b, 'PITCH'))[0]     # THETA and YAW only
    # A refusal stays in ho.message (the panel redraws its status from it every tick).
    assert ho.failed and 'THETA, YAW only' in ho.message
    assert ho.measure_turns(i, turns)[0]
    end = time.monotonic() + 120
    while ho.busy and time.monotonic() < end:
        b.poll()
        ho.tick()
        time.sleep(0.005)
    assert not ho.busy and not ho.failed, ho.message
    scan = ho.turn_scans[i]
    # Counterclockwise, clockwise, counterclockwise...
    assert (len(scan.forward), len(scan.backward)) == (turns // 2, (turns + 1) // 2)
    per_turn = sim.gate_periods[i]                          # the pretend gate's true turn
    assert all(abs(t - per_turn) <= 300 for t in scan.turns), scan.turns
    spu = ho.turn_results[i].values[('steps_per_unit',)]
    assert spu == pytest.approx(j.steps_per_unit, rel=5e-3)
    assert 'steps_per_unit:' in calibrate.snippet(j, ho.turn_results[i])
    # The find (one fast leg), a run per turn (fast and slow legs: fast is 2x slow), the
    # unwind.
    assert len(moves) == turns + 2
    speeds = {round(v, 6) for legs in moves[1:-1] for _, v, _ in legs}
    assert speeds == {round(slow, 6), round(2 * slow, 6)}
    assert {round(v, 6) for _, v, _ in moves[0] + moves[-1]} == {round(2 * slow, 6)}
    # It unwound back to the start: an earlier HOME's count is still good.
    assert b.steps[i] == start
    assert (i in ho.homed) == home_first
    if home_first:
        assert abs(ho.reading(i) - j.homing.end) < 1e-3


def test_set_home_here_then_jog_without_homing(bench):
    """FOCUS: call where it is 0 (no HOME), then jog and read from there."""
    b, _sim = bench
    i = _index(b, 'FOCUS')
    ho = HomeOffset(b)
    assert not ho.jog(i, 1.0)[0]                       # nothing known yet
    assert ho.set_home_here(i)[0], ho.message
    assert i in ho.homed and b.position_known(i)
    assert ho.reading(i) == pytest.approx(0.0, abs=1e-9)
    for _ in range(5):                                 # tick() keeps it (no other HOME)
        b.poll()
        ho.tick()
    assert i in ho.homed, ho.message
    assert ho.jog(i, 15.0)[0]
    assert ho.set_home_here(i) == (False, 'Not while moving')
    _wait(b, ho)
    assert math.degrees(ho.reading(i)) == pytest.approx(15.0, abs=0.1)
    assert ho.offset(i) is not None
