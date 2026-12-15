"""Focus calibration: readings, the checks, the CSV, and that the YAML is a lens table that
camera_path_ik's lens model accepts and interpolates the same way as the graph."""

import math

import pytest
import yaml

from arm_bench.focus_cal import DEFAULT_DISTANCES_CM, FocusCalibration

# A helicoid lens: angle proportional to 1/distance (300 deg at 20 cm).
MEASURED = {20: 300.0, 30: 200.0, 40: 150.0, 50: 120.0, 60: 100.0}
SHORT = (20, 30, 40, 50, 60)   # an example list, not the defaults


def _measured():
    cal = FocusCalibration(SHORT)
    for d, a in MEASURED.items():
        cal.record(d, a)
    return cal


def test_starts_with_the_default_distances_and_no_readings():
    cal = FocusCalibration()
    assert cal.distances == [float(d) for d in DEFAULT_DISTANCES_CM] == [70, 75, 80, 90, 100, 110, 120, 150]
    assert cal.points() == []
    assert cal.problems() == ['no distances recorded yet']
    assert cal.curve(30) is None


def test_repeats_give_the_mean_and_spread_and_undo_drops_the_last():
    cal = FocusCalibration(SHORT)
    cal.record(30, 199.0)
    cal.record(30, 201.5)
    cal.record(30, 200.5)
    assert cal.mean(30) == pytest.approx(200.333, abs=1e-3)
    assert cal.spread(30) == pytest.approx(2.5)
    cal.undo(30)
    assert cal.readings[30] == [199.0, 201.5]
    cal.clear(30)
    assert cal.readings[30] == [] and cal.mean(30) is None and cal.spread(30) is None
    assert cal.spread(40) is None


def test_add_and_remove_distances():
    cal = FocusCalibration(SHORT)
    assert cal.add_distance(70) == 70.0
    assert cal.add_distance(25.5) == 25.5
    assert cal.distances == [20, 25.5, 30, 40, 50, 60, 70]
    cal.remove_distance(25.5)
    assert 25.5 not in cal.distances
    with pytest.raises(ValueError):
        cal.add_distance(0)


def test_problems_catch_angles_out_of_order_or_past_infinity():
    cal = _measured()
    assert cal.problems() == []
    cal.record(50, 400.0)          # mean (120 + 400) / 2 = 260: more than 40 cm's 150
    assert any('50 cm' in p and '40 cm' in p for p in cal.problems())
    cal = FocusCalibration(SHORT)
    cal.record(60, -1.0)
    assert any('below 0' in p for p in cal.problems())


def test_curve_is_linear_in_inverse_distance_through_the_points():
    cal = _measured()
    for d, a in MEASURED.items():
        assert cal.curve(d) == pytest.approx(a)
    # Proportional to 1/d (and through 0 at infinity), so it stays on 6000 / d between and
    # beyond the points; nearer than the nearest point it holds the close end.
    for d in (25, 35, 45, 55, 80, 200, 1000):
        assert cal.curve(d) == pytest.approx(6000.0 / d)
    assert cal.curve(10) == pytest.approx(300.0)


def test_snippet_is_a_lens_table_that_lens_py_reads_the_same_way():
    lens_mod = pytest.importorskip('camera_path_ik.lens')
    cal = _measured()
    cal.record(40, 152.0)          # a repeat: the mean (151) is what goes in
    data = yaml.safe_load(cal.snippet())
    assert data['model'] == 'table'
    assert data['min_focus_m'] == pytest.approx(0.2)
    assert [math.isinf(p[0]) for p in data['points']][0]
    assert [0.4, 151.0] in data['points']
    lens = lens_mod.LensModel.from_dict({'name': 'test', **data})
    assert lens.min_focus == pytest.approx(0.2)
    for d_cm in (20, 22, 27, 33, 40, 47, 60, 75, 150, 500):
        assert math.degrees(lens.angle(d_cm / 100)) == pytest.approx(cal.curve(d_cm))


# The arm's readings of 2026-12-14: 0 at the close-focus stop, growing toward infinity.
FROM_CLOSE = {70: 0, 75: 15, 80: 30, 90: 64, 100: 85, 110: 110, 120: 123, 130: 140,
              150: 163, 160: 173, 180: 184, 200: 199}


def _from_close(throw_deg=300.0):
    cal = FocusCalibration(distances_cm=(), throw_deg=throw_deg)
    for d, a in FROM_CLOSE.items():
        cal.record(d, a)
    return cal


def test_counting_from_the_close_stop_is_valid_and_fits_infinity():
    cal = _from_close()
    assert cal.counts_from() == 'close'
    assert cal.problems() == []
    # A line in 1/d through the 4 farthest points reaches ~302 deg: capped at the throw.
    angle, how = cal.infinity_angle()
    assert angle == 300.0 and 'capped' in how
    assert _from_close(None).infinity_angle()[0] == pytest.approx(301.76, abs=0.01)
    assert _measured().counts_from() == 'infinity'
    assert _measured().infinity_angle() == (0.0, 'the infinity stop (0)')
    for d, a in FROM_CLOSE.items():
        assert cal.curve(d) == pytest.approx(a)
    assert cal.curve(50) == 0.0                     # nearer than 0.7 m: the close stop
    assert 199 < cal.curve(10_000) < 300            # far: heading for the infinity end


def test_angles_must_go_one_way_and_stay_in_the_throw():
    cal = _from_close()
    cal.clear(100)
    cal.record(100, 20.0)                           # between 80 (30) and 90 (64): wrong way
    assert any('100 cm' in p and 'grow' in p for p in cal.problems())
    cal = _from_close()
    cal.record(200, 450.0)                          # mean 324.5: past the 300 deg throw
    assert any('past the 300 deg throw' in p for p in cal.problems())


def test_close_stop_snippet_is_a_table_lens_py_reads_the_same_way():
    lens_mod = pytest.importorskip('camera_path_ik.lens')
    cal = _from_close()
    text = cal.snippet()
    assert '0 = the close-focus stop' in text
    data = yaml.safe_load(text)
    assert [math.inf, 300.0] in data['points'] and [0.7, 0.0] in data['points']
    lens = lens_mod.LensModel.from_dict({'name': 'test', **data})
    assert lens.min_focus == pytest.approx(0.7)
    for d_cm in (60, 70, 72, 85, 100, 140, 175, 200, 300, 1000):
        assert math.degrees(lens.angle(d_cm / 100)) == pytest.approx(cal.curve(d_cm))
    assert math.degrees(lens.angle(math.inf)) == pytest.approx(300.0)


def test_save_and_load_keep_readings_and_empty_distances(tmp_path):
    path = tmp_path / 'sub' / 'focus_calibration.csv'
    cal = FocusCalibration(SHORT)
    cal.record(20, 300.0, when=1000)
    cal.record(20, 302.0, when=1001)
    cal.record(45, 133.25, when=1002)
    cal.save(path)
    back = FocusCalibration.load(path)
    assert back.distances == [20, 30, 40, 45, 50, 60]
    assert back.readings[20] == [300.0, 302.0]
    assert back.readings[45] == [133.25]
    assert back.readings[30] == []
    assert back.times[20] == [1000, 1001]


def test_load_with_no_file_starts_fresh_and_a_bad_file_says_so(tmp_path):
    assert FocusCalibration.load(tmp_path / 'none.csv').distances == [70, 75, 80, 90, 100, 110, 120, 150]
    bad = tmp_path / 'bad.csv'
    bad.write_text('time,distance_cm,angle_deg\n1,abc,3\n')
    with pytest.raises(ValueError):
        FocusCalibration.load(bad)
