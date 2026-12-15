import math
from pathlib import Path

import pytest

from camera_path_ik.lens import LensConfigError, LensModel

CONFIG = Path(__file__).resolve().parents[2] / 'arm_config' / 'config' / 'lens.yaml'


def test_shipped_config_loads():
    # The arm's calibration: 0 at the close-focus stop (0.7 m), 300 deg toward infinity.
    lens = LensModel.load(CONFIG)
    assert lens.min_focus == pytest.approx(0.70)
    assert lens.angle(0.70) == pytest.approx(0.0)
    assert lens.angle(math.inf) == pytest.approx(math.radians(300))
    # Every angle it can give is inside FOCUS's limits (0 to throw_deg, arm.yaml).
    for d in (0.3, 0.7, 0.85, 1.0, 1.7, 2.5, 4.0, 20.0, math.inf):
        assert 0.0 <= lens.angle(d) <= math.radians(300) + 1e-12


def test_ideal_is_proportional_to_inverse_distance():
    lens = LensModel.ideal('35mm', 300, 0.7)
    assert math.degrees(lens.angle(0.7)) == pytest.approx(300)
    assert math.degrees(lens.angle(1.4)) == pytest.approx(150)
    assert math.degrees(lens.angle(7.0)) == pytest.approx(30)
    assert lens.angle(math.inf) == 0.0


def test_too_close_is_clamped_to_the_close_stop():
    lens = LensModel.ideal('35mm', 300, 0.7)
    assert lens.too_close(0.5) and not lens.too_close(0.7)
    assert lens.angle(0.5) == lens.max_angle
    assert lens.angle(0.0) == lens.max_angle


def test_table_matches_ideal_when_given_ideal_points():
    ideal = LensModel.ideal('35mm', 300, 0.7)
    table = LensModel.table('35mm', [(math.inf, 0), (0.7, 300)])
    for d in (0.7, 0.9, 1.3, 2.5, 10.0, 100.0):
        assert table.angle(d) == pytest.approx(ideal.angle(d))


def test_table_interpolates_between_marks_in_inverse_distance():
    # Engraved-mark style table; points in any order.
    table = LensModel.table('marks', [(1.0, 200), (math.inf, 0), (0.7, 300), (2.0, 90)])
    assert table.min_focus == pytest.approx(0.7)
    assert math.degrees(table.angle(1.0)) == pytest.approx(200)
    # Halfway between 1/2 and 1/1 in inverse distance is 1/(0.75) = 1.333 m.
    assert math.degrees(table.angle(1 / 0.75)) == pytest.approx(145)
    assert math.degrees(table.angle(4.0)) == pytest.approx(45)


def test_table_may_count_from_the_close_focus_stop():
    # 0 at the close stop (0.7 m), growing toward infinity: the arm's calibration.
    table = LensModel.table('close', [(0.7, 0), (1.0, 90), (math.inf, 300)])
    assert table.min_focus == pytest.approx(0.7)
    assert table.max_angle == 0.0                              # the close-focus end
    assert math.degrees(table.angle(1.0)) == pytest.approx(90)
    assert math.degrees(table.angle(0.5)) == 0.0               # too close: clamped there
    assert math.degrees(table.angle(math.inf)) == pytest.approx(300)
    # Halfway in 1/d between 1/1 and 1/inf (= 0.5 1/m, 2 m): halfway in angle.
    assert math.degrees(table.angle(2.0)) == pytest.approx(195)


def test_table_angles_must_change_one_way():
    with pytest.raises(LensConfigError, match='one way only'):
        LensModel.table('bad', [(0.7, 0), (1.0, 90), (2.0, 50)])


def test_sensor_offset_is_added_to_the_distance():
    lens = LensModel.ideal('35mm', 300, 0.7, sensor_offset=0.02)
    assert lens.focus_distance((0, 0, 0), (0, 1.0, 0)) == pytest.approx(1.02)


@pytest.mark.parametrize('data', [
    {'model': 'zoom'},
    {'model': 'ideal', 'throw_deg': 0, 'min_focus_m': 0.7},
    {'model': 'table', 'points': [[1.0, 10]]},
    {'model': 'table', 'points': [[1.0, 10], [2.0, 50], [3.0, 20]]},   # changes direction
    {'model': 'table', 'points': [[0.0, 10], [2.0, 5]]},
])
def test_bad_configs_are_refused(data):
    with pytest.raises(LensConfigError):
        LensModel.from_dict(data)
