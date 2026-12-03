"""The arm's hardware config (config/arm.yaml and config/lens.yaml), loaded and checked.

No ROS here (ament_index_python is only used to find the installed files), so every tool and
test can use it.

    from arm_config import load
    cfg = load()                        # installed share dir, else the source tree
    cfg = load(path)                    # an explicit arm.yaml
    cfg = load(board_joints=JOINTS)     # also check the joint order against the protocol
    j = cfg.joint('THETA')
    j.steps_per_unit, j.min, j.max, j.continuous, j.drivers, j.unit
    j.to_steps(x), j.to_units(s), j.step_limits(), j.max_rate()
    cfg.jog.lateral.speed, cfg.jog.z.accel, ...   # live jogging's camera limits (None: none)

`JointConfig.min/max` are the limits the planner, jogging and the board use. For a continuous
joint those are home +/- WIDE_STEPS (effectively none); the yaml's own min/max are kept in
`limit_min/limit_max`, for the URDF and for when the joint stops being continuous.
"""

import logging
import math
import os
from dataclasses import dataclass, field

import yaml

log = logging.getLogger(__name__)

# Board soft limits for a continuous joint, steps either side of home: effectively none.
WIDE_STEPS = 200_000_000

DRIVER_TYPES = ('TMC5160', 'TMC2209')
SLOTS = range(8)               # Octopus Driver0..Driver7
MIN_CURRENT_MA = 50
# Highest run current (mA RMS) each driver can be set to, from the sense resistors in the
# firmware (kRSense5160 = 0.075, kRSense2209 = 0.110 ohm): TMCStepper's full scale is
# 325 mV / (Rsense + 0.02) / sqrt(2), i.e. 2419 and 1768 mA.
MAX_CURRENT_MA = {'TMC5160': 2400, 'TMC2209': 1750}
MAX_DRIVER_NAME = 7
BOARD_TYPE = {'TMC5160': '5160', 'TMC2209': '2209'}   # as DRIVER sends it
KINDS = {'revolute': 'rad', 'prismatic': 'm', 'focus': 'rad'}


class ConfigError(ValueError):
    """arm.yaml is wrong; the message names the joint."""


@dataclass(frozen=True)
class DriverConfig:
    name: str
    slot: int
    type: str                  # TMC5160 | TMC2209
    run_current_ma: int
    invert_dir: bool = False


@dataclass
class JointConfig:
    name: str              # board name (protocol.JOINTS)
    urdf_name: str
    steps_per_unit: float
    home: float            # joint position at step 0, rad or m
    min: float             # effective limits (see the module docstring)
    max: float
    max_velocity: float
    max_accel: float
    microsteps: int = 16
    motor_steps_per_rev: int = 3200   # full_steps_per_rev x microsteps
    kind: str = 'revolute'
    continuous: bool = False
    limit_min: float = None     # the yaml's min/max (default: min/max)
    limit_max: float = None
    transmission: dict = field(default_factory=dict)
    drivers: tuple = ()

    def __post_init__(self):
        if self.limit_min is None:
            self.limit_min = self.min
        if self.limit_max is None:
            self.limit_max = self.max

    @property
    def unit(self):
        return KINDS.get(self.kind, 'rad')

    @property
    def run_current_ma(self):
        return self.drivers[0].run_current_ma if self.drivers else 0

    def to_steps(self, value):
        return round((value - self.home) * self.steps_per_unit)

    def to_units(self, steps):
        return self.home + steps / self.steps_per_unit

    def step_limits(self):
        lo, hi = sorted((self.to_steps(self.min), self.to_steps(self.max)))
        return lo, hi

    def max_rate(self):
        """Top speed for the board, steps/s: a margin over max_velocity, because rounding
        positions to whole steps makes short segments look slightly faster."""
        return math.ceil(self.max_velocity * abs(self.steps_per_unit) * 1.1 + 100)


@dataclass(frozen=True)
class JogAxis:
    speed: float           # full stick, unit/s
    accel: float           # unit/s^2


JOG_AXES = ('lateral', 'z', 'pan', 'tilt', 'focus')


@dataclass(frozen=True)
class JogConfig:
    """Live jogging's limits, on the camera rather than the joints (the yaml's `jog:`)."""
    lateral: JogAxis       # wrist x/y, m/s: one limit on the velocity vector
    z: JogAxis             # camera height, m/s
    pan: JogAxis           # camera heading, rad/s
    tilt: JogAxis          # Pitch, rad/s
    focus: JogAxis         # focus ring, rad/s


class ArmConfig:

    def __init__(self, joints, lens=None, full_steps_per_rev=200, path=None, lens_path=None,
                 jog=None):
        self.joints = list(joints)
        self.jog = jog
        self.lens = lens or {}
        self.full_steps_per_rev = full_steps_per_rev
        self.path = path
        self.lens_path = lens_path

    @property
    def names(self):
        return tuple(j.name for j in self.joints)

    @property
    def urdf_names(self):
        return [j.urdf_name for j in self.joints]

    @property
    def drivers(self):
        """Every (joint, driver) in config order: the board's driver table."""
        return [(j, d) for j in self.joints for d in j.drivers]

    def driver_rows(self):
        """The arguments of each DRIVER request (protocol v3), in table order:
        (name, joint, slot, 5160|2209, invert 0|1, current_ma, microsteps)."""
        return [(d.name, j.name, d.slot, BOARD_TYPE[d.type], int(d.invert_dir),
                 d.run_current_ma, j.microsteps) for j, d in self.drivers]

    def joint(self, name):
        for j in self.joints:
            if name in (j.name, j.urdf_name):
                return j
        raise KeyError(f'no joint {name!r}; joints are {", ".join(self.names)}')

    def check_order(self, board_joints):
        if self.names != tuple(board_joints):
            raise ConfigError(f'joints must be listed in the order {tuple(board_joints)}, '
                              f'got {self.names}')

    def to_steps(self, values):
        return [j.to_steps(v) for j, v in zip(self.joints, values)]

    def to_units(self, steps):
        return [j.to_units(s) for j, s in zip(self.joints, steps)]

    def reorder(self, names, positions):
        """Positions given for `names` (URDF names, any order) -> board order. Raises
        KeyError naming the joints that are missing."""
        index = {n: i for i, n in enumerate(names)}
        missing = [n for n in self.urdf_names if n not in index]
        if missing:
            raise KeyError(', '.join(missing))
        return [positions[index[n]] for n in self.urdf_names]


# --- files ---------------------------------------------------------------------------------

def config_dir():
    """The installed share/arm_config/config, else this package's source tree."""
    try:
        from ament_index_python.packages import get_package_share_directory
        d = os.path.join(get_package_share_directory('arm_config'), 'config')
        if os.path.isdir(d):
            return d
    except Exception:   # not installed, or no ament_index_python
        pass
    return os.path.normpath(os.path.join(os.path.dirname(__file__), '..', 'config'))


def default_path():
    return os.path.join(config_dir(), 'arm.yaml')


def lens_path():
    return os.path.join(config_dir(), 'lens.yaml')


def load(path=None, board_joints=None):
    """Load and check arm.yaml (and the lens file it names). Raises ConfigError."""
    path = path or default_path()
    with open(path) as f:
        data = yaml.safe_load(f)
    return parse(data, os.path.dirname(os.path.abspath(path)), path, board_joints)


# --- parsing and checks --------------------------------------------------------------------

def steps_per_unit(full_steps, microsteps, transmission, where='joint'):
    """Motor steps (with microstepping) per rad, or per m for a belt."""
    t = transmission or {}
    steps_per_rev = full_steps * microsteps
    if set(t) == {'reduction'}:
        return steps_per_rev * float(t['reduction']) / (2 * math.pi)
    if set(t) == {'motor_teeth', 'joint_teeth'}:
        return steps_per_rev * float(t['joint_teeth']) / float(t['motor_teeth']) / (2 * math.pi)
    if set(t) == {'belt_pitch_mm', 'pulley_teeth'}:
        return steps_per_rev / (float(t['belt_pitch_mm']) * float(t['pulley_teeth']) / 1000)
    raise ConfigError(f'{where}: transmission must be {{reduction}}, '
                      f'{{motor_teeth, joint_teeth}} or {{belt_pitch_mm, pulley_teeth}}, '
                      f'got {t}')


def _driver(name, raw):
    where = f'{name}: driver {raw.get("name", "?")}'
    try:
        d = DriverConfig(name=str(raw['name']), slot=int(raw['slot']), type=str(raw['type']),
                         run_current_ma=int(raw['run_current_ma']),
                         invert_dir=bool(raw.get('invert_dir', False)))
    except KeyError as e:
        raise ConfigError(f'{where}: missing {e.args[0]}') from None
    if not (1 <= len(d.name) <= MAX_DRIVER_NAME and d.name.isalnum()):
        raise ConfigError(f'{where}: name must be 1..{MAX_DRIVER_NAME} letters or digits '
                          f'(the firmware keeps it in a char[8])')
    if d.slot not in SLOTS:
        raise ConfigError(f'{where}: slot {d.slot} is not 0..7')
    if d.type not in DRIVER_TYPES:
        raise ConfigError(f'{where}: type {d.type!r} is not one of {DRIVER_TYPES}')
    top = MAX_CURRENT_MA[d.type]
    if not MIN_CURRENT_MA <= d.run_current_ma <= top:
        raise ConfigError(f'{where}: run_current_ma {d.run_current_ma} is outside '
                          f'{MIN_CURRENT_MA}..{top} for a {d.type}')
    return d


def _joint(name, raw, full_steps, lens):
    def need(key):
        if key not in raw:
            raise ConfigError(f'{name}: missing {key}')
        return raw[key]

    if 'jog_velocity' in raw:
        raise ConfigError(f'{name}: jog_velocity is gone; jogging\'s limits are in the '
                          'top-level jog: section now')
    kind = raw.get('kind', 'revolute')
    if kind not in KINDS:
        raise ConfigError(f'{name}: kind {kind!r} is not one of {tuple(KINDS)}')
    microsteps = int(need('microsteps'))
    if not (1 <= microsteps <= 256 and microsteps & (microsteps - 1) == 0):
        raise ConfigError(f'{name}: microsteps {microsteps} is not a power of two 1..256')

    computed = steps_per_unit(full_steps, microsteps, need('transmission'), name)
    spu = computed
    if 'steps_per_unit' in raw:
        spu = float(raw['steps_per_unit'])
        log.warning('%s: steps_per_unit %.4f from the yaml overrides the computed %.4f',
                    name, spu, computed)

    if raw.get('limits_from_lens'):
        if 'min' in raw or 'max' in raw:
            raise ConfigError(f'{name}: limits_from_lens is set, so give no min/max')
        if 'throw_deg' not in lens:
            raise ConfigError(f'{name}: limits_from_lens, but the lens file has no throw_deg')
        lo, hi = 0.0, math.radians(float(lens['throw_deg']))
    else:
        lo, hi = float(need('min')), float(need('max'))
    if lo > hi:
        raise ConfigError(f'{name}: min {lo} is above max {hi}')

    drivers = tuple(_driver(name, d) for d in raw.get('drivers') or ())
    if not drivers:
        raise ConfigError(f'{name}: has no drivers')
    currents = {d.run_current_ma for d in drivers}
    if len(currents) > 1:
        raise ConfigError(f'{name}: every driver on a joint needs the same run_current_ma '
                          f'(D-12), got {sorted(currents)}')

    home = float(need('home'))
    continuous = bool(raw.get('continuous', False))
    if continuous:
        wide = WIDE_STEPS / abs(spu)
        eff_lo, eff_hi = home - wide, home + wide
    else:
        eff_lo, eff_hi = lo, hi
    return JointConfig(
        name=name, urdf_name=str(need('urdf_name')), steps_per_unit=spu, home=home,
        min=eff_lo, max=eff_hi, max_velocity=float(need('max_velocity')),
        max_accel=float(need('max_accel')), microsteps=microsteps,
        motor_steps_per_rev=full_steps * microsteps,
        kind=kind, continuous=continuous,
        limit_min=lo, limit_max=hi, transmission=dict(raw['transmission']), drivers=drivers)


def _jog(raw):
    """The `jog:` section (None if there is none: live jogging is then unavailable)."""
    if raw is None:
        return None
    if not isinstance(raw, dict):
        raise ConfigError('jog: must be a mapping of ' + ', '.join(JOG_AXES))
    unknown = sorted(set(raw) - set(JOG_AXES))
    if unknown:
        raise ConfigError(f'jog: unknown {", ".join(unknown)} (expected {", ".join(JOG_AXES)})')
    axes = {}
    for name in JOG_AXES:
        a = raw.get(name)
        if not isinstance(a, dict) or 'speed' not in a or 'accel' not in a:
            raise ConfigError(f'jog: {name} needs speed and accel')
        speed, accel = float(a['speed']), float(a['accel'])
        if not (speed > 0 and accel > 0):
            raise ConfigError(f'jog: {name} speed and accel must be above 0')
        axes[name] = JogAxis(speed, accel)
    return JogConfig(**axes)


def parse(data, base_dir, path=None, board_joints=None):
    full_steps = int(data.get('full_steps_per_rev', 200))
    lens, lens_file = {}, None
    if data.get('lens'):
        lens_file = os.path.join(base_dir, data['lens'])
        with open(lens_file) as f:
            lens = yaml.safe_load(f) or {}
    raw_joints = data.get('joints')
    if not isinstance(raw_joints, dict) or not raw_joints:
        raise ConfigError('joints must be a mapping keyed by board name')
    joints = [_joint(str(n), raw or {}, full_steps, lens) for n, raw in raw_joints.items()]

    seen = {}
    for j in joints:
        for d in j.drivers:
            if d.slot in seen:
                raise ConfigError(f'{j.name}: driver {d.name} uses slot {d.slot}, already '
                                  f'used by {seen[d.slot]}')
            seen[d.slot] = d.name
    names = [d.name for j in joints for d in j.drivers]
    dup = sorted({n for n in names if names.count(n) > 1})
    if dup:
        raise ConfigError(f'driver names must be unique, repeated: {", ".join(dup)}')

    cfg = ArmConfig(joints, lens, full_steps, path, lens_file, jog=_jog(data.get('jog')))
    if board_joints is not None:
        cfg.check_order(board_joints)
    return cfg
