import math
import os
import threading
import time
from pathlib import Path

import pytest

from arm_bridge.fake_board import BoardSim, pretend_world, serve
from arm_bridge.planner import load_config

from arm_bench import calibrate, homing_tune
from arm_bench.bench import Bench

CONFIG = Path(__file__).resolve().parents[2] / 'arm_config' / 'config' / 'arm.yaml'


def _joint(config, name):
    return next(j for j in config.joints if j.name == name)


# ----- the math --------------------------------------------------------------------------

def test_kinds():
    config = load_config(CONFIG)
    kinds = {j.name: calibrate.kind(j) for j in config.joints}
    assert kinds == {'THETA': 'turn', 'Z': 'jog', 'R': 'stall', 'YAW': 'turn',
                     'PITCH': 'marks', 'FOCUS': 'focus'}


def test_home_trip_puts_the_touches_back_in_the_old_count():
    run = homing_tune.Run('YAW', 'home', -1)
    run.passes[0] = homing_tune.Pass(0, touch=5030)     # the fast search: old count
    for n, t in ((1, 2), (2, -1), (3, 0)):              # touches: new count (stop_pos 0)
        run.passes[n] = homing_tune.Pass(n, touch=t)
    assert calibrate.home_trip(run, 0) == 5030           # median 0 = the fast trip
    run.passes[3].touch = 4
    assert calibrate.home_trip(run, 0) == 5032           # median 2
    assert calibrate.home_trip(run, 100) == 5030 + 2 - 100
    del run.passes[1], run.passes[2], run.passes[3]
    assert calibrate.home_trip(run, 0) == 5030           # no touches: the fast trip


def test_wrap():
    assert calibrate.wrap(0.5) == pytest.approx(0.5)
    assert calibrate.wrap(-0.5 - 2 * math.pi) == pytest.approx(-0.5)
    assert calibrate.wrap(math.pi) == pytest.approx(math.pi)
    assert calibrate.wrap(-math.pi) == pytest.approx(math.pi)


def test_turns_give_steps_per_unit_and_the_origin_gives_gate_at():
    config = load_config(CONFIG)
    yaw = _joint(config, 'YAW')
    turn = 2 * math.pi * yaw.steps_per_unit
    cal = calibrate.JointCal(turns=[round(turn * 1.01)] * 2 + [round(turn * 1.01) + 6])
    r = calibrate.compute(yaw, cal)
    assert 'Set origin here' in r.todo
    cal.origin, cal.gate = 0, -round(0.3 * turn * 1.01)   # the gate 0.3 turn clockwise
    r = calibrate.compute(yaw, cal)
    spu = r.values[('steps_per_unit',)]
    assert spu == pytest.approx(yaw.steps_per_unit * 1.01, rel=1e-3)
    assert r.values[('homing', 'gate_at')] == pytest.approx(-0.3 * 2 * math.pi, abs=1e-3)
    assert 'spread 6' in r.notes[('steps_per_unit',)]
    text = calibrate.snippet(yaw, r, when='now')
    assert text.splitlines()[0].startswith('  YAW:')
    assert '    steps_per_unit: ' in text and '\n    homing:\n      gate_at: ' in text
    assert calibrate.check(str(CONFIG), 'YAW', r.values) is None


def test_pitch_two_marks():
    config = load_config(CONFIG)
    pitch = _joint(config, 'PITCH')
    quarter = round(math.pi / 2 * pitch.steps_per_unit)
    # Pitch homes by stall camera-back (+, camera up): the stop 100 deg up from level.
    stop = round(math.radians(100) * pitch.steps_per_unit)
    cal = calibrate.JointCal(origin=0, stop=stop, second=-quarter)
    r = calibrate.compute(pitch, cal)
    assert r.values[('steps_per_unit',)] == pytest.approx(pitch.steps_per_unit, rel=1e-3)
    assert r.values[('homing', 'stop_at')] == pytest.approx(math.radians(100), abs=1e-3)
    assert ('homing', 'gate_at') not in r.values
    # Both limits stay as arm.yaml has them; backoff is set so homing ends on max.
    backoff = math.radians(100) - pitch.limit_max
    assert r.values[('homing', 'backoff')] == pytest.approx(backoff, abs=1e-3)
    assert ('max',) not in r.values and ('min',) not in r.values and not r.todo
    assert calibrate.check(CONFIG, 'PITCH', r.values) is None
    # A second mark the wrong way round is not used.
    cal.second = quarter
    r = calibrate.compute(pitch, cal)
    assert ('steps_per_unit',) not in r.values and 'opposite sign' in r.warnings[0]


def test_z_origin_top_and_limits():
    config = load_config(CONFIG)
    z = _joint(config, 'Z')
    spu = z.steps_per_unit
    cal = calibrate.JointCal(origin=0, stop=round(0.6 * spu), far=-round(0.012 * spu))
    r = calibrate.compute(z, cal)
    assert r.values[('homing', 'stop_at')] == pytest.approx(0.6, abs=1e-4)
    assert r.values[('max',)] == pytest.approx(0.595, abs=1e-4)
    assert r.values[('min',)] == 0.0                     # DEFAULT: the origin
    assert '12.0 mm below the origin' in r.notes[('note',)]
    assert ('steps_per_unit',) not in r.values
    cal.measured = 0.58                                  # the tape says 580 mm
    r = calibrate.compute(z, cal)
    assert r.values[('steps_per_unit',)] == pytest.approx(spu * 0.6 / 0.58, rel=1e-4)
    assert r.values[('homing', 'stop_at')] == pytest.approx(0.58, abs=1e-4)
    assert calibrate.check(str(CONFIG), 'Z', r.values) is None
    cal.z_min = calibrate.Z_MIN_ABOVE
    r = calibrate.compute(z, cal)
    assert r.values[('min',)] == pytest.approx(0.005) and 'outside the limits' in r.warnings[0]


def test_r_limits_sit_inside_each_stop():
    config = load_config(CONFIG)
    rj = _joint(config, 'R')
    cal = calibrate.JointCal(origin=0, stop=0, far=round(0.4 * rj.steps_per_unit))
    r = calibrate.compute(rj, cal)
    assert r.values[('homing', 'stop_at')] == 0.0
    assert r.values[('min',)] == pytest.approx(0.005)
    assert r.values[('max',)] == pytest.approx(0.395, abs=1e-4)
    assert any('home (0' in w for w in r.warnings)       # 0 sits under min: flagged
    assert calibrate.check(str(CONFIG), 'R', r.values) is None
    cal.measured = 0.41
    r = calibrate.compute(rj, cal)
    assert r.values[('steps_per_unit',)] == pytest.approx(rj.steps_per_unit * 0.4 / 0.41,
                                                          rel=1e-4)


def test_focus_steps_per_unit_from_the_lens_throw():
    config = load_config(CONFIG)
    f = _joint(config, 'FOCUS')
    throw = math.radians(config.lens['throw_deg'])
    cal = calibrate.JointCal(origin=0, stop=0, far=round(throw * f.steps_per_unit * 0.98))
    r = calibrate.compute(f, cal, config.lens)
    assert r.values == {('steps_per_unit',): pytest.approx(f.steps_per_unit * 0.98, rel=1e-4)}
    assert calibrate.check(str(CONFIG), 'FOCUS', r.values) is None


def test_check_reports_arm_config_errors():
    why = calibrate.check(str(CONFIG), 'R', {('min',): 0.5, ('max',): 0.4})
    assert 'min 0.5 is above max 0.4' in why


def test_merged_leaves_the_rest_alone():
    data = {'joints': {'Z': {'min': -0.3, 'homing': {'stop_at': 0.45, 'sgt': 0}}}}
    out = calibrate.merged(data, 'Z', {('min',): 0.0, ('homing', 'stop_at'): 0.6})
    assert out['joints']['Z'] == {'min': 0.0, 'homing': {'stop_at': 0.6, 'sgt': 0}}
    assert data['joints']['Z']['min'] == -0.3


# ----- against the fake board ------------------------------------------------------------

@pytest.fixture
def cal_bench(tmp_path):
    link = str(tmp_path / 'octopus')
    config = load_config(CONFIG)
    far_stops, gate_periods = pretend_world(config)
    sim = BoardSim(home_speedup=40, seed=4, far_stops=far_stops, gate_periods=gate_periods)
    threading.Thread(target=serve, args=(link, sim), daemon=True).start()
    for _ in range(300):
        if os.path.exists(link):
            break
        time.sleep(0.01)
    b = Bench(config, link, str(tmp_path / 'ranges.yaml'), str(tmp_path / 'results.csv'),
              log=lambda m: None)
    assert b.connect(link)
    assert b.enable_all()[0]
    yield b, calibrate.Calibrator(b), sim
    b.disconnect()


def _run(b, c, result, timeout=60.0):
    ok, message = result
    assert ok, message
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        b.poll()
        c.tick()
        if not c.busy and not b.moving:
            return
        time.sleep(0.005)
    raise AssertionError(f'timed out: {c.message!r}')


def _index(b, name):
    return [j.name for j in b.config.joints].index(name)


def _move(b, c, i, steps):
    _run(b, c, c._run(c._move(i, steps)))


def test_theta_full_turns_and_origin(cal_bench):
    b, c, sim = cal_bench
    i = _index(b, 'THETA')
    theta = b.arm_config.joints[i]
    _run(b, c, c.measure_turns(i, turns=2), timeout=90.0)
    cal = c.cal(i)
    period = sim.gate_periods[i]
    assert len(cal.turns) == 2 and all(abs(t - period) <= 2 for t in cal.turns), cal.turns
    assert cal.gate == 0                                 # HOME: the gate is gate_at (0)
    _move(b, c, i, 3000)
    assert c.set_origin(i)[0]
    assert b.steps[i] == 0 and cal.origin == 0 and cal.gate == -3000
    r = calibrate.compute(theta, cal)
    assert r.values[('steps_per_unit',)] == pytest.approx(theta.steps_per_unit, rel=1e-3)
    assert r.values[('homing', 'gate_at')] == pytest.approx(-3000 / theta.steps_per_unit,
                                                            abs=1e-3)


def test_pitch_home_and_marks(cal_bench):
    b, c, _ = cal_bench
    i = _index(b, 'PITCH')
    pitch = b.arm_config.joints[i]
    _run(b, c, c.home(i))
    stop_pos = pitch.to_steps(pitch.homing.stop_at)
    assert c.cal(i).stop == stop_pos and c.cal(i).gate is None
    _move(b, c, i, 800)
    assert c.set_origin(i)[0]
    quarter = round(math.pi / 2 * pitch.steps_per_unit)
    _move(b, c, i, -quarter)
    assert c.mark_second(i, -math.pi / 2)[0]
    r = calibrate.compute(pitch, c.cal(i))
    assert r.values[('steps_per_unit',)] == pytest.approx(pitch.steps_per_unit, rel=1e-3)
    stop_at = (stop_pos - 800) / pitch.steps_per_unit
    assert r.values[('homing', 'stop_at')] == pytest.approx(stop_at, abs=1e-4)
    assert r.values[('homing', 'backoff')] == pytest.approx(stop_at - pitch.limit_max, abs=1e-4)
    assert ('max',) not in r.values


def test_z_down_origin_top_and_back(cal_bench):
    b, c, sim = cal_bench
    i = _index(b, 'Z')
    z = b.arm_config.joints[i]
    _run(b, c, c.find_far(i))                            # into the base
    cal = c.cal(i)
    assert cal.far is not None and cal.far < 0
    _move(b, c, i, 0)                                    # "jog" up to the origin
    assert c.set_origin(i)[0]
    # The pretend motor slipped against the base, so the count is off the truth: where the
    # origin really is, from the pretend top stop (arm.yaml's stop_at).
    top = (z.to_steps(z.homing.stop_at) - sim.true_off[i]) / z.steps_per_unit
    _run(b, c, c.find_top(i))                            # HOME up, then back to the origin
    assert b.steps[i] == cal.origin
    r = calibrate.compute(z, cal)
    assert r.values[('homing', 'stop_at')] == pytest.approx(top, abs=5e-4)
    assert r.values[('min',)] == 0.0
    assert r.values[('max',)] == pytest.approx(top - 0.005, abs=5e-4)
    # Off by 1 mm: jog and Set origin here again; the top moves with it.
    _move(b, c, i, cal.origin + round(0.001 * z.steps_per_unit))
    assert c.set_origin(i)[0]
    r = calibrate.compute(z, cal)
    assert r.values[('homing', 'stop_at')] == pytest.approx(top - 0.001, abs=5e-4)
    assert calibrate.check(str(CONFIG), 'Z', r.values) is None


def test_r_and_focus_home_then_far_stop(cal_bench, monkeypatch):
    b, c, sim = cal_bench
    for name in ('R', 'FOCUS'):
        i = _index(b, name)
        j = b.arm_config.joints[i]
        _run(b, c, c.home(i))          # Focus: sgt 0, the learned-baseline drop alone
        cal = c.cal(i)
        assert cal.origin == 0 and cal.stop == 0
        if name == 'FOCUS':
            # Driving into the far stop needs the DIAG backstop (sgt > 0) on a TMC2209.
            assert j.homing.sgt == 0
            ok, message = c.find_far(i)
            assert not ok and 'needs the DIAG backstop' in message
            tuned = b.tuned_joint
            monkeypatch.setattr(b, 'tuned_joint',
                                lambda k, o=None: tuned(k, {**(o or {}), 'sgt': 30}))
        _run(b, c, c.find_far(i))
        assert b.steps[i] == j.to_steps(j.homing.end)    # back at the homing end
        r = calibrate.compute(j, cal, b.arm_config.lens)
        far = sim.far_stops[i] / j.steps_per_unit
        if name == 'R':
            # The drive into the far stop ends on the backstop, which the pretend driver
            # raises on a random reading once pushed (as a real one lags): the count runs on
            # a few full steps past the stop (true_off). Compare in the count's frame.
            counted = (sim.far_stops[i] - sim.true_off[i]) / j.steps_per_unit
            assert counted - far < 0.004                     # the run-on: a few mm at most
            assert r.values[('max',)] == pytest.approx(counted - 0.005, abs=1e-4)
            assert r.values[('min',)] == pytest.approx(0.005)
        else:
            # The pretend StallGuard reading sags before each stop, so the stalls come a
            # little early at both ends: within a few percent.
            assert r.values[('steps_per_unit',)] == pytest.approx(
                j.steps_per_unit * far / math.radians(b.arm_config.lens['throw_deg']),
                rel=3e-2)
        assert calibrate.check(str(CONFIG), name, r.values) is None


def test_homing_tab_lists_stall_joints_only(cal_bench):
    b, _, _ = cal_bench
    names = [b.config.joints[i].name for i in b.homing_joints()]
    assert names == ['Z', 'R', 'PITCH', 'FOCUS']
