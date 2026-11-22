"""
Check that the xacro renders the same arm as the original plain URDF.

The original is copied from main into fixtures/. Only each arm joint's type and <limit> may
differ: they now come from arm_config.
"""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from arm_description_v2 import load_urdf, robot_description
import pytest
import yaml

HERE = Path(__file__).resolve().parent
ORIGINAL = HERE / 'fixtures' / 'camera_arm_v2_original.urdf'
CONFIG_DIR = HERE.parents[1] / 'arm_config' / 'config'
ARM_JOINTS = {'Theta': 'THETA', 'Z': 'Z', 'R': 'R', 'Yaw': 'YAW', 'Pitch': 'PITCH'}

pytest.importorskip('xacro')


@pytest.fixture(scope='module')
def rendered():
    return ET.fromstring(robot_description(arm_config_dir=CONFIG_DIR))


@pytest.fixture(scope='module')
def config():
    with open(CONFIG_DIR / 'arm.yaml') as f:
        return yaml.safe_load(f)


def _same_value(a, b):
    try:
        return [float(x) for x in a.split()] == [float(x) for x in b.split()]
    except ValueError:
        return a == b


def _compare(want, got, path, joint=None):
    assert got.tag == want.tag, path
    if want.tag == 'joint':
        joint = want.get('name')
    flexible = joint in ARM_JOINTS
    if flexible and want.tag == 'limit':
        return      # checked against the yaml below
    keys = set(want.attrib) | set(got.attrib)
    if flexible and want.tag == 'joint':
        keys.discard('type')
    for k in keys:
        assert k in want.attrib and k in got.attrib, f'{path}: attribute {k}'
        assert _same_value(want.get(k), got.get(k)), \
            f'{path}@{k}: {want.get(k)!r} != {got.get(k)!r}'
    assert [c.tag for c in want] == [c.tag for c in got], path
    for i, (w, g) in enumerate(zip(want, got)):
        _compare(w, g, f'{path}/{w.tag}[{w.get("name", i)}]', joint)


def test_geometry_matches_the_original_urdf(rendered):
    _compare(ET.parse(ORIGINAL).getroot(), rendered, 'robot')


def test_types_and_limits_come_from_arm_config(rendered, config):
    joints = {j.get('name'): j for j in rendered.iter('joint')}
    for urdf_name, board in ARM_JOINTS.items():
        c = config['joints'][board]
        j = joints[urdf_name]
        assert j.get('type') == ('continuous' if c['continuous'] else c['kind']), urdf_name
        limit = j.find('limit')
        assert float(limit.get('lower')) == c['min'], urdf_name
        assert float(limit.get('upper')) == c['max'], urdf_name
        assert float(limit.get('velocity')) == c['max_velocity'], urdf_name


def test_turning_continuous_off_gives_a_revolute_joint(tmp_path, config):
    config['joints']['YAW']['continuous'] = False
    (tmp_path / 'arm.yaml').write_text(yaml.safe_dump(config))
    root = ET.fromstring(robot_description(arm_config_dir=tmp_path))
    yaw = next(j for j in root.iter('joint') if j.get('name') == 'Yaw')
    assert yaw.get('type') == 'revolute'
    assert float(yaw.find('limit').get('upper')) == pytest.approx(math.pi, abs=0.01)


def test_load_urdf_reads_plain_files():
    assert load_urdf(ORIGINAL) == ORIGINAL.read_text()
