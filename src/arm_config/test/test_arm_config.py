import copy
import math
import os

import pytest
import yaml

import arm_config

from arm_config import WIDE_STEPS, ConfigError, load, parse
from arm_config.cli import lines

CONFIG_DIR = os.path.join(os.path.dirname(__file__), '..', 'config')
CONFIG = os.path.join(CONFIG_DIR, 'arm.yaml')
BOARD_JOINTS = ('THETA', 'Z', 'R', 'YAW', 'PITCH', 'FOCUS')


@pytest.fixture
def raw():
    with open(CONFIG) as f:
        return yaml.safe_load(f)


def _parse(data, **kw):
    return parse(data, CONFIG_DIR, **kw)


def test_computed_steps_per_unit_match_the_old_hand_typed_values():
    cfg = load(CONFIG, board_joints=BOARD_JOINTS)
    # The old arm_bridge arm.yaml's values. YAW was typed as 7053.71; the exact value of
    # 200 * 16 * 277/20 / 2 pi is 7053.75.
    want = {'THETA': 4583.66, 'Z': 80000.0, 'R': 80000.0, 'YAW': 7053.75,
            'PITCH': 3819.72, 'FOCUS': 916.73}
    for name, spu in want.items():
        assert cfg.joint(name).steps_per_unit == pytest.approx(spu, abs=0.01), name


def test_transmission_forms():
    cfg = load(CONFIG)
    assert cfg.joint('THETA').microsteps == 8
    assert cfg.joint('Z').unit == 'm'
    assert cfg.joint('Focus') is cfg.joint('FOCUS')     # by URDF name too


def test_focus_limits_come_from_the_lens():
    cfg = load(CONFIG)
    focus = cfg.joint('FOCUS')
    assert focus.min == 0.0
    assert focus.max == pytest.approx(math.radians(300))
    assert focus.run_current_ma == 1000


def test_continuous_joints_get_wide_limits_and_keep_the_yaml_ones():
    cfg = load(CONFIG)
    theta = cfg.joint('THETA')
    assert theta.continuous
    assert theta.step_limits() == (-WIDE_STEPS, WIDE_STEPS)
    assert (theta.limit_min, theta.limit_max) == (-3.14, 3.14)
    z = cfg.joint('Z')
    assert not z.continuous
    assert (z.min, z.max) == (-0.3, 0.45)
    assert z.step_limits() == (-24000, 36000)   # home 0.0


def test_driver_table_order():
    cfg = load(CONFIG)
    assert [d.name for _, d in cfg.drivers] == ['THETA', 'Z1', 'Z2', 'R', 'YAW', 'PITCH',
                                                'FOCUS']
    out = lines(cfg)
    assert out[1] == '- DRIVER Z1 Z 6 5160 0 2000 16'
    assert out[7] == '- COMMIT 7'
    assert out[-1] == '- LIMITS FOCUS 0 4800 3126'


def test_steps_per_unit_override(raw, monkeypatch):
    warnings = []
    monkeypatch.setattr(arm_config.log, 'warning', lambda *a: warnings.append(a[0] % a[1:]))
    raw['joints']['FOCUS']['steps_per_unit'] = 900.0
    assert _parse(raw).joint('FOCUS').steps_per_unit == 900.0
    assert 'overrides the computed 916.7' in warnings[0]


def test_order_check(raw):
    joints = raw['joints']
    raw['joints'] = {'Z': joints.pop('Z'), **joints}
    _parse(raw)     # fine without a board order
    with pytest.raises(ConfigError, match='order'):
        _parse(raw, board_joints=BOARD_JOINTS)


def _set(raw, joint, key, value, driver=None):
    data = copy.deepcopy(raw)
    target = data['joints'][joint]
    if driver is not None:
        target = target['drivers'][driver]
    if value is None:
        del target[key]
    else:
        target[key] = value
    return data


@pytest.mark.parametrize('joint, key, value, driver, message', [
    ('Z', 'slot', 7, 1, 'Z: driver Z2 uses slot 7, already used by THETA'),
    ('R', 'slot', 8, 0, 'R: driver R: slot 8 is not 0..7'),
    ('R', 'drivers', [], None, 'R: has no drivers'),
    ('YAW', 'type', 'TMC2130', 0, 'YAW: driver YAW: type'),
    ('YAW', 'microsteps', 12, None, 'YAW: microsteps 12 is not a power of two'),
    ('YAW', 'microsteps', 512, None, 'YAW: microsteps 512'),
    ('Z', 'run_current_ma', 1500, 1, r'Z: every driver on a joint needs the same'),
    ('PITCH', 'run_current_ma', 2000, 0, r'PITCH: driver PITCH: run_current_ma 2000 is '
                                         r'outside 50\.\.1750'),
    ('R', 'run_current_ma', 2500, 0, r'R: driver R: run_current_ma 2500'),
    ('R', 'run_current_ma', 10, 0, r'R: driver R: run_current_ma 10'),
    ('R', 'min', 1.0, None, 'R: min 1.0 is above max 0.39'),
    ('R', 'max', None, None, 'R: missing max'),
    ('FOCUS', 'max', 1.0, None, 'FOCUS: limits_from_lens is set'),
    ('THETA', 'transmission', {'teeth': 3}, None, 'THETA: transmission must be'),
    ('THETA', 'kind', 'linear', None, "THETA: kind 'linear'"),
    ('R', 'name', 'Z1', 0, r'Z1: driver R: uses slot|repeated: Z1'),
    ('R', 'name', 'LONGNAME', 0, 'R: driver LONGNAME: name must be'),
])
def test_validation_errors(raw, joint, key, value, driver, message):
    with pytest.raises(ConfigError, match=message):
        _parse(_set(raw, joint, key, value, driver))


def test_joints_must_be_a_mapping(raw):
    raw['joints'] = list(raw['joints'].values())
    with pytest.raises(ConfigError, match='mapping'):
        _parse(raw)


def test_jog_section_is_the_camera_limits(raw):
    jog = _parse(raw).jog
    assert (jog.lateral.speed, jog.lateral.accel) == (0.1, 0.3)
    assert (jog.z.speed, jog.pan.speed, jog.tilt.speed) == (0.1, 1.0, 0.5)
    del raw['jog']
    assert _parse(raw).jog is None          # live jogging then unavailable


@pytest.mark.parametrize('jog, message', [
    ('fast', 'must be a mapping'),
    ({'sideways': {'speed': 1, 'accel': 1}}, 'unknown sideways'),
    ({'lateral': {'speed': 0.1}}, 'lateral needs speed and accel'),
])
def test_jog_section_errors(raw, jog, message):
    if isinstance(jog, dict) and 'sideways' not in jog:
        jog = {**raw['jog'], **jog}
    raw['jog'] = jog
    with pytest.raises(ConfigError, match=message):
        _parse(raw)


def test_jog_section_needs_positive_values(raw):
    raw['jog']['pan'] = {'speed': 1.0, 'accel': 0}
    with pytest.raises(ConfigError, match='pan speed and accel must be above 0'):
        _parse(raw)


def test_old_jog_velocity_is_refused(raw):
    raw['joints']['THETA']['jog_velocity'] = 0.5
    with pytest.raises(ConfigError, match='THETA: jog_velocity is gone'):
        _parse(raw)
