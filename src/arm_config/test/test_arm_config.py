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


def test_computed_steps_per_unit_match_the_old_hand_typed_values(raw):
    # Computed from the transmissions: without arm.yaml's measured overrides (YAW).
    for joint in raw['joints'].values():
        joint.pop('steps_per_unit', None)
    cfg = _parse(raw, board_joints=BOARD_JOINTS)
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
    assert (z.min, z.max) == (0.0, 0.268)
    assert z.step_limits() == (0, 21440)        # home 0.0


def test_driver_table_order():
    cfg = load(CONFIG)
    assert [d.name for _, d in cfg.drivers] == ['THETA', 'Z1', 'Z2', 'R', 'YAW', 'PITCH',
                                                'FOCUS']
    out = lines(cfg)
    assert out[1] == '- DRIVER Z1 Z 6 5160 0 2000 16'
    assert out[7] == '- COMMIT 7'
    assert out[13] == '- LIMITS FOCUS 0 4800 3126'
    assert out[14:] == ['- HOMECFG THETA -1 458 2292 9167 30253 0 92 1375 229',
                        '- HOMEGATE THETA 1 3 14',
                        '- HOMECFG Z 1 3200 4800 24000 28000 21609 400 0 1600',
                        '- HOMESG Z 0 2000 40 3 2 16 3 40',
                        '- HOMECFG R -1 3200 8000 40000 20800 0 800 2400 1600',
                        '- HOMESG R 0 1100 40 3 2 16 3 40',
                        '- HOMECFG YAW -1 713 3564 28513 47047 0 143 2138 356',
                        '- HOMEGATE YAW 1 3 21',
                        '- HOMECFG PITCH 1 1528 1528 15279 15279 6000 6000 573 0',
                        '- HOMESG PITCH 25 1200 0 2 3 8 0 0',
                        '- HOMECFG FOCUS -1 477 917 9167 5501 0 28 413 367',
                        '- HOMESG FOCUS 0 1000 40 2 2 8 3 28']


def test_steps_per_unit_override(raw, monkeypatch):
    warnings = []
    monkeypatch.setattr(arm_config.log, 'warning', lambda *a: warnings.append(a[0] % a[1:]))
    raw['joints']['FOCUS']['steps_per_unit'] = 900.0
    assert _parse(raw).joint('FOCUS').steps_per_unit == 900.0
    assert any('FOCUS' in w and 'overrides the computed 916.7' in w for w in warnings)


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
    ('R', 'min', 1.0, None, 'R: min 1.0 is above max 0.195'),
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


# ----- homing (D-38) -----------------------------------------------------------------------

def test_homing_blocks_turn_into_homecfg_and_homesg_steps():
    cfg = load(CONFIG)
    z, r, focus = cfg.joint('Z'), cfg.joint('R'), cfg.joint('FOCUS')
    assert z.homegate_args() is None                    # stall, not a gate
    # 80000 steps/m: 0.04 m/s = 3200 steps/s, 0.06 m/s = 4800, 0.3 m/s^2 = 24000, 5 mm = 400.
    assert z.homecfg_args() == ('Z', 1, 3200, 4800, 24000, 28000, z.to_steps(z.homing.stop_at),
                                400, 0, 1600)
    # drop 0.4 = 40 %, max_spread 0.5 mm = 40 steps.
    assert z.homesg_args() == ('Z', z.homing.sgt, z.homing.current_ma, 40, 3, 2, 16, 3, 40)
    assert r.homing.direction == -1 and r.homing.end == pytest.approx(0.01)
    assert r.homecfg_args()[6] == 0 and r.homecfg_args()[8] == 2400   # stop at step 0
    assert focus.homing.sgt == 0 and focus.homesg_args()[1] == 0    # no DIAG backstop
    text = '\n'.join(lines(cfg))
    assert '- HOMECFG Z 1 3200 4800 24000' in text and '- HOMESG FOCUS 0 1000' in text


def test_blind_distance_grows_with_speed():
    z = load(CONFIG).joint('Z')
    assert 0 < z.blind_distance(0.02) < z.blind_distance(z.homing.speed) < z.homing.retouch
    assert z.blind_distance(z.homing.fast_speed) > z.blind_distance(z.homing.speed)


@pytest.mark.parametrize('change, message', [
    ({'direction': 0}, 'direction must be'),
    ({'speed': 0}, 'above 0'),
    ({'sgt': 64}, 'sgt 64 is outside'),
    ({'current_ma': 2100}, 'the run current'),
    ({'stop_at': 0.26}, 'max limit is past the hard stop'),
    ({'backoff': 0.9}, 'outside the limits'),
    ({'touches': 6}, 'touches must be'),
    ({'retouch': 0}, 'touches need a retouch'),
    ({'retouch': 0.001}, 'retouch 0.001 is shorter'),
    ({'drop': 0.95}, 'drop must be'),
    ({'filter': 9}, 'filter 1..'),
    ({'max_spread': -1}, "can't be negative"),
    ({'speeed': 1}, 'unknown speeed'),
])
def test_bad_homing_is_refused(raw, change, message):
    raw['joints']['Z']['homing'].update(change)
    with pytest.raises(ConfigError, match=message):
        _parse(raw)


def test_short_clearance_is_refused(raw):
    raw['joints']['R']['homing']['clearance'] = 0.001
    with pytest.raises(ConfigError, match='clearance 0.001 is shorter'):
        _parse(raw)


def test_homing_is_missing_a_key(raw):
    del raw['joints']['R']['homing']['sgt']
    with pytest.raises(ConfigError, match='R: homing: missing sgt'):
        _parse(raw)


def test_focus_sgthrs_range(raw):
    raw['joints']['FOCUS']['homing']['sgt'] = 300
    with pytest.raises(ConfigError, match='outside 0..255 for a TMC2209'):
        _parse(raw)


def test_stall_homing_needs_tmc5160s_or_one_tmc2209(raw):
    raw['joints']['Z']['drivers'][1]['type'] = 'TMC2209'
    for drv in raw['joints']['Z']['drivers']:
        drv['run_current_ma'] = 1600
    raw['joints']['Z']['homing']['current_ma'] = 1000
    with pytest.raises(ConfigError, match='needs TMC5160 drivers or a single TMC2209'):
        _parse(raw)


# ----- gate homing (D-40) ------------------------------------------------------------------

def test_gate_homing_turns_into_homecfg_and_homegate_steps():
    cfg = load(CONFIG)
    theta, yaw = cfg.joint('THETA'), cfg.joint('YAW')
    for j in (theta, yaw):
        h = j.homing
        assert h.method == 'gate' and h.direction == -1      # clockwise
        assert h.blocked_reads == 1 and j.homesg_args() is None
        assert [c for c, _ in j.homing_requests()] == ['HOMECFG', 'HOMEGATE']
    # Yaw: 7128.28 steps/rad (measured). gate_at -> stop_pos, flag_width -> clearance.
    assert yaw.homecfg_args() == ('YAW', -1, 713, 3564, 28513, 47047, 0, 143, 2138, 356)
    assert yaw.homegate_args() == ('YAW', 1, 3, 21)
    assert yaw.homing.gate_at == 0.0 and yaw.homing.end == pytest.approx(0.02)
    text = '\n'.join(lines(cfg))
    assert '- HOMEGATE THETA 1 3 14' in text and '- HOMESG Z 0 2000' in text


def test_gate_blocked_reads_is_one_global_setting(raw):
    raw['gate_blocked_reads'] = 0
    cfg = _parse(raw)
    assert {cfg.joint(n).homegate_args()[1] for n in ('THETA', 'YAW')} == {0}
    del raw['gate_blocked_reads']
    assert _parse(raw).joint('YAW').homing.blocked_reads == 1   # the default
    for bad in (2, 'high', True):
        raw['gate_blocked_reads'] = bad
        with pytest.raises(ConfigError, match='gate_blocked_reads must be 1 or 0'):
            _parse(raw)


@pytest.mark.parametrize('change, message', [
    ({'direction': 0}, 'direction must be'),
    ({'flag_width': 0}, 'flag_width must be above 0'),
    ({'search': 0}, 'above 0'),
    ({'touches': 6}, 'touches must be'),
    ({'retouch': 0}, 'touches need a retouch'),
    ({'backoff': -0.1}, "can't be negative"),
    ({'gate_at': 3.5}, 'outside the limits'),
    ({'sgt': 30}, r'unknown sgt \(sgt: stall homing only\)'),
    ({'stop_at': 0.0}, 'stall homing only'),
    ({'method': 'switch'}, "method 'switch' is not one of"),
])
def test_bad_gate_homing_is_refused(raw, change, message):
    raw['joints']['YAW']['homing'].update(change)
    with pytest.raises(ConfigError, match=message):
        _parse(raw)


def test_pitch_homes_camera_back_by_stall():
    # Pitch tilts CAMERA BACK (+1, camera up) into its hard stop on its one TMC2209
    # (StallGuard4) in one fast pass, no touches: that stall is the stop (straight up), and
    # homing ends level, 90 deg down.
    pitch = load(CONFIG).joint('PITCH')
    h = pitch.homing
    assert h.method == 'stall' and h.direction == 1 and h.touches == 0
    assert pitch.homegate_args() is None
    assert [c for c, _ in pitch.homing_requests()] == ['HOMECFG', 'HOMESG']
    assert h.stop_at == pytest.approx(math.pi / 2, abs=1e-4)
    assert h.end == pytest.approx(0.0, abs=1e-4) == pitch.home
    assert h.sgt == 25 and h.drop == 0         # stops at SG <= 2 x 25 = 50, nothing else
    assert h.clearance >= pitch.blind_distance(h.fast_speed)


def test_pitch_stall_stop_must_be_past_max(raw):
    raw['joints']['PITCH']['homing']['stop_at'] = 0.7     # under max (0.7854)
    with pytest.raises(ConfigError, match='PITCH: homing: the max limit is past the hard stop'):
        _parse(raw)


def test_tmc2209_needs_the_drop_or_the_diag_backstop(raw):
    # sgt 0: no DIAG backstop (no jumper needed), so the learned-baseline drop must be on.
    h = raw['joints']['FOCUS']['homing']
    assert h['sgt'] == 0 and h['drop'] > 0
    h['drop'] = 0
    with pytest.raises(ConfigError, match='FOCUS: homing: sgt 0 .* drop 0'):
        _parse(raw)
    h['sgt'] = 30                          # the backstop alone is allowed
    assert _parse(raw).joint('FOCUS').homing.sgt == 30


def test_gate_homing_is_missing_a_key(raw):
    del raw['joints']['YAW']['homing']['gate_at']
    with pytest.raises(ConfigError, match='YAW: homing: missing gate_at'):
        _parse(raw)


def test_gate_homing_has_no_stall_checks(raw):
    # A gate may sit inside the range (no "limit past the stop"), on any driver, with a short
    # retouch (no blind distance).
    h = raw['joints']['THETA']['homing']
    h.update(gate_at=-1.0, retouch=0.0005)
    raw['joints']['THETA']['continuous'] = False
    assert _parse(raw).joint('THETA').homing.gate_at == -1.0


# ----- the full homing cycle (home_sequence) -----------------------------------------------

def test_home_sequence_is_r_yaw_turn_z_pitch_r():
    cfg = load(CONFIG)
    assert [str(s) for s in cfg.home_sequence] == [
        'home R', 'move R to 0', 'home YAW', 'turn YAW by 20 deg', 'home Z', 'home PITCH',
        'move R to 0.01']
    turn = cfg.home_sequence[3]
    assert turn.kind == 'turn' and turn.value == pytest.approx(math.radians(20))
    r = cfg.joint('R')
    assert r.min == 0.01 and r.homing.end == pytest.approx(r.min)   # R homes to 1 cm out
    assert arm_config.move_range(r) == (0.0, r.max)       # the cycle may pull R in to its stop


@pytest.mark.parametrize('sequence, message', [
    (['move R 0.05', 'home R'], 'home R earlier in the cycle first'),
    (['home R', 'move R -0.01'], r'-0.01 is outside \[0, 0.195\]'),
    (['home R', 'move R 0.0'], 'R ends at 0, outside its limits'),
    (['turn YAW 20', 'home YAW'], 'home YAW earlier in the cycle first'),
    (['home R', 'turn R 20'], 'turn is for revolute joints'),
    (['home YAW', 'turn YAW left'], "'left' is not a number of degrees"),
    # Pitch homes level (0); 100 deg up is past its straight-up stop, 60 past its max (45).
    (['home PITCH', 'turn PITCH 100'], r'is outside \[-1.5708, 1.5708\]'),
    (['home PITCH', 'turn PITCH 60'], 'PITCH ends at 1.0472'),
    (['home Q'], 'no joint Q'),
    (['spin R'], 'want "home <JOINT>"'),
    (['home R', 'move R far'], "'far' is not a number"),
    ('home R', 'must be a list'),
])
def test_bad_home_sequence_is_refused(raw, sequence, message):
    raw['home_sequence'] = sequence
    with pytest.raises(ConfigError, match=message):
        _parse(raw)


def test_home_sequence_is_optional(raw):
    del raw['home_sequence']
    assert _parse(raw).home_sequence == []
