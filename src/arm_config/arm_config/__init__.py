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
    j.homing, j.homing_requests()     # homing (None, or [(HOMECFG, args), (HOMESG|HOMEGATE, args)])
    j.homecfg_args(), j.homesg_args(), j.homegate_args()   # each of those alone (None: n/a)
    cfg.jog.lateral.speed, cfg.jog.z.accel, ...   # live jogging's camera limits (None: none)
    cfg.home_sequence   # the full homing cycle: [HomeStep('home', 'R'), HomeStep('move', 'R', 0.0)..]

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
HOMING_METHODS = ('stall', 'gate')   # D-38 StallGuard into a hard stop; D-40 optical gate
# The `sgt` each driver type takes: TMC5160 SGT (shifts the StallGuard2 reading's range),
# TMC2209 SGTHRS (its DIAG pin trips at SG_RESULT <= 2 x SGTHRS).
SGT_RANGE = {'TMC5160': (-64, 63), 'TMC2209': (0, 255)}
# The firmware's homing constants (arm_firmware_v3), for the blind-distance check.
HOME_SETTLE_S = 0.060        # StallGuard ignored this long once at speed
HOME_UART_SAMPLE_S = 0.010   # TMC2209: at most one reading this often
MAX_TOUCHES = 5
MAX_FILTER = 8
MAX_LEARN = 64


class ConfigError(ValueError):
    """arm.yaml is wrong; the message names the joint."""


@dataclass(frozen=True)
class DriverConfig:
    name: str
    slot: int
    type: str                  # TMC5160 | TMC2209
    run_current_ma: int
    invert_dir: bool = False


@dataclass(frozen=True)
class HomingConfig:
    """A joint's `homing:` block. method stall (D-38, D-36): find a hard stop by StallGuard;
    method gate (D-40): find where an optical gate trips. Units are the joint's (m or rad,
    per s, per s^2). A gate keeps gate_at in stop_at and flag_width in clearance, and has
    no StallGuard settings (sgt, current_ma 0)."""
    direction: int         # +1 / -1: the way to the hard stop (or the gate)
    speed: float           # the touches (the accurate approaches)
    fast_speed: float      # the first search, which finds the stop roughly
    accel: float
    search: float          # longest first search before giving up
    stop_at: float         # the joint's position against the stop
    backoff: float         # moved off the stop at the end
    sgt: int               # TMC5160 SGT -64..63 / TMC2209 SGTHRS 0..255
    current_ma: int        # driver current while homing
    clearance: float = 0.0   # moved away from the stop first (0: not)
    touches: int = 3       # slow approaches after the first search (0: that search alone)
    retouch: float = 0.0   # backed off before each touch
    max_spread: float = 0.0  # touches further apart: HOME_FAILED (0: no check)
    drop: float = 0.4      # stall = the averaged reading this fraction under the baseline
    filter: int = 3        # readings averaged
    confirm: int = 2       # averages in a row under the threshold
    learn: int = 16        # readings that make the baseline
    method: str = 'stall'
    blocked_reads: int = 1   # gate: the pin's level with the flag in it (gate_blocked_reads)

    @property
    def gate_at(self):
        """Gate: where the gate trips, approached in `direction`."""
        return self.stop_at

    @property
    def flag_width(self):
        """Gate: the most the flag can block the gate."""
        return self.clearance

    @property
    def end(self):
        """Where the joint is once homed."""
        return self.stop_at - self.direction * self.backoff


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
    homing: HomingConfig = None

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

    def homecfg_args(self):
        """HOMECFG's arguments (the moves), in steps: (joint, dir, rate, fast_rate, accel,
        search, stop_pos, backoff, clearance, retouch). None if the joint has no homing."""
        h = self.homing
        if h is None:
            return None
        spu = abs(self.steps_per_unit)
        direction = h.direction if self.steps_per_unit > 0 else -h.direction
        return (self.name, direction, max(1, round(h.speed * spu)),
                max(1, round(h.fast_speed * spu)), max(1, round(h.accel * spu)),
                math.ceil(h.search * spu), self.to_steps(h.stop_at), round(h.backoff * spu),
                round(h.clearance * spu), round(h.retouch * spu))

    def homesg_args(self):
        """HOMESG's arguments (the stall detection): (joint, sgt, current_ma, drop_pct,
        filter, confirm, learn, touches, max_spread steps). None if no stall homing."""
        h = self.homing
        if h is None or h.method != 'stall':
            return None
        return (self.name, h.sgt, h.current_ma, round(h.drop * 100), h.filter, h.confirm,
                h.learn, h.touches, round(h.max_spread * abs(self.steps_per_unit)))

    def homegate_args(self):
        """HOMEGATE's arguments (D-40): (joint, blocked 0|1, touches, max_spread steps). None
        if the joint doesn't home to a gate."""
        h = self.homing
        if h is None or h.method != 'gate':
            return None
        return (self.name, h.blocked_reads, h.touches,
                round(h.max_spread * abs(self.steps_per_unit)))

    def homing_requests(self):
        """The requests that set up this joint's homing on the board, as (command, args):
        HOMECFG, then HOMESG (stall) or HOMEGATE (gate). [] if no homing."""
        if self.homing is None:
            return []
        if self.homing.method == 'gate':
            return [('HOMECFG', self.homecfg_args()), ('HOMEGATE', self.homegate_args())]
        return [('HOMECFG', self.homecfg_args()), ('HOMESG', self.homesg_args())]

    def blind_distance(self, speed):
        """How far an approach at `speed` goes before it can see a stall: the ramp, the
        settle time, and the readings that learn the baseline and fill the average (one
        per full step; a TMC2209 at most one per 10 ms)."""
        h = self.homing
        full_step = self.microsteps / abs(self.steps_per_unit)
        per_reading = full_step
        if self.drivers[0].type == 'TMC2209':
            per_reading = max(full_step, speed * HOME_UART_SAMPLE_S)
        readings = h.learn + h.filter + h.confirm
        return speed * speed / (2 * h.accel) + speed * HOME_SETTLE_S + readings * per_reading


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


@dataclass(frozen=True)
class HomeStep:
    """One step of the full homing cycle (arm.yaml home_sequence:)."""
    kind: str              # 'home' (HOME by its homing: block) | 'move' (to `value`) |
    #                        'turn' (by `value` from where it is)
    joint: str             # board name
    value: float = None    # move: joint units ('min'/'max' already resolved); turn: rad

    def __str__(self):
        if self.kind == 'home':
            return f'home {self.joint}'
        if self.kind == 'turn':
            return f'turn {self.joint} by {math.degrees(self.value):g} deg'
        return f'move {self.joint} to {self.value:g}'


class ArmConfig:

    def __init__(self, joints, lens=None, full_steps_per_rev=200, path=None, lens_path=None,
                 jog=None, home_sequence=()):
        self.joints = list(joints)
        self.jog = jog
        self.home_sequence = list(home_sequence)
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


def _joint(name, raw, full_steps, lens, gate_blocked_reads=1):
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

    homing = _homing(name, raw.get('homing'), lo, hi, drivers, gate_blocked_reads)
    home = float(need('home'))
    continuous = bool(raw.get('continuous', False))
    if continuous:
        wide = WIDE_STEPS / abs(spu)
        eff_lo, eff_hi = home - wide, home + wide
    else:
        eff_lo, eff_hi = lo, hi
    joint = JointConfig(
        name=name, urdf_name=str(need('urdf_name')), steps_per_unit=spu, home=home,
        min=eff_lo, max=eff_hi, max_velocity=float(need('max_velocity')),
        max_accel=float(need('max_accel')), microsteps=microsteps,
        motor_steps_per_rev=full_steps * microsteps,
        kind=kind, continuous=continuous,
        limit_min=lo, limit_max=hi, transmission=dict(raw['transmission']), drivers=drivers,
        homing=homing)
    _check_blind(joint)
    return joint


# method stall (the default)
HOMING_KEYS = {'method', 'direction', 'speed', 'fast_speed', 'accel', 'search', 'stop_at',
               'backoff', 'clearance', 'touches', 'retouch', 'max_spread', 'drop', 'filter',
               'confirm', 'learn', 'sgt', 'current_ma'}
HOMING_REQUIRED = {'direction', 'speed', 'fast_speed', 'accel', 'search', 'stop_at', 'backoff',
                   'sgt', 'current_ma'}
# method gate (D-40)
GATE_KEYS = {'method', 'direction', 'speed', 'fast_speed', 'accel', 'search', 'gate_at',
             'flag_width', 'backoff', 'touches', 'retouch', 'max_spread'}
GATE_REQUIRED = {'method', 'direction', 'speed', 'fast_speed', 'accel', 'search', 'gate_at',
                 'flag_width', 'backoff'}


def _homing(name, raw, lo, hi, drivers, gate_blocked_reads=1):
    """A joint's `homing:` block, checked (None if there is none). The blind-distance checks
    need the whole joint: _check_blind runs after."""
    if raw is None:
        return None
    where = f'{name}: homing'
    if not isinstance(raw, dict):
        raise ConfigError(f'{where} must be a mapping')
    method = raw.get('method', 'stall')
    if method not in HOMING_METHODS:
        raise ConfigError(f'{where}: method {method!r} is not one of {HOMING_METHODS}')
    if method == 'gate':
        return _gate_homing(where, raw, lo, hi, gate_blocked_reads)
    unknown = sorted(set(raw) - HOMING_KEYS)
    if unknown:
        raise ConfigError(f'{where}: unknown {", ".join(unknown)}')
    missing = sorted(HOMING_REQUIRED - set(raw))
    if missing:
        raise ConfigError(f'{where}: missing {", ".join(missing)}')
    d = HomingConfig(0, 0, 0, 0, 0, 0, 0, 0, 0)   # for the defaults
    h = HomingConfig(
        direction=int(raw['direction']), speed=float(raw['speed']),
        fast_speed=float(raw['fast_speed']), accel=float(raw['accel']),
        search=float(raw['search']), stop_at=float(raw['stop_at']),
        backoff=float(raw['backoff']), sgt=int(raw['sgt']), current_ma=int(raw['current_ma']),
        clearance=float(raw.get('clearance', d.clearance)),
        touches=int(raw.get('touches', d.touches)), retouch=float(raw.get('retouch', d.retouch)),
        max_spread=float(raw.get('max_spread', d.max_spread)),
        drop=float(raw.get('drop', d.drop)), filter=int(raw.get('filter', d.filter)),
        confirm=int(raw.get('confirm', d.confirm)), learn=int(raw.get('learn', d.learn)),
        method=method)
    if h.direction not in (1, -1):
        raise ConfigError(f'{where}: direction must be +1 or -1')
    if not (h.speed > 0 and h.fast_speed > 0 and h.accel > 0 and h.search > 0):
        raise ConfigError(f'{where}: speed, fast_speed, accel and search must be above 0')
    if min(h.backoff, h.clearance, h.retouch, h.max_spread) < 0:
        raise ConfigError(f'{where}: backoff, clearance, retouch and max_spread can\'t be '
                          'negative')
    if not 0 <= h.touches <= MAX_TOUCHES:
        raise ConfigError(f'{where}: touches must be 0..{MAX_TOUCHES}')
    if h.touches and not h.retouch > 0:
        raise ConfigError(f'{where}: touches need a retouch distance above 0')
    if not 0 <= h.drop <= 0.9:
        raise ConfigError(f'{where}: drop must be 0..0.9 (a fraction of the baseline; 0 = '
                          'the backstop alone)')
    if not (1 <= h.filter <= MAX_FILTER and 1 <= h.confirm <= 8 and 1 <= h.learn <= MAX_LEARN):
        raise ConfigError(f'{where}: filter 1..{MAX_FILTER}, confirm 1..8, learn '
                          f'1..{MAX_LEARN}')
    types = {drv.type for drv in drivers}
    if types == {'TMC5160'}:
        kind = 'TMC5160'
    elif types == {'TMC2209'} and len(drivers) == 1:
        kind = 'TMC2209'
    else:
        raise ConfigError(f'{where}: stall homing needs TMC5160 drivers or a single TMC2209')
    sgt_lo, sgt_hi = SGT_RANGE[kind]
    if not sgt_lo <= h.sgt <= sgt_hi:
        raise ConfigError(f'{where}: sgt {h.sgt} is outside {sgt_lo}..{sgt_hi} for a {kind}')
    if kind == 'TMC2209' and h.sgt == 0 and h.drop == 0:
        raise ConfigError(f'{where}: sgt 0 (no DIAG backstop) and drop 0 (no baseline drop): '
                          'nothing would see the stall')
    run = drivers[0].run_current_ma
    if not MIN_CURRENT_MA <= h.current_ma <= run:
        raise ConfigError(f'{where}: current_ma {h.current_ma} is outside '
                          f'{MIN_CURRENT_MA}..{run} (the run current)')
    # The soft limit on the stop's side can't be past the stop, and homing must end inside
    # the limits.
    if (h.direction > 0 and hi > h.stop_at + 1e-9) or (h.direction < 0 and lo < h.stop_at - 1e-9):
        raise ConfigError(f'{where}: the {"max" if h.direction > 0 else "min"} limit is past '
                          f'the hard stop (stop_at {h.stop_at})')
    if not lo - 1e-9 <= h.end <= hi + 1e-9:
        raise ConfigError(f'{where}: stop_at - direction x backoff = {h.end:g} is outside the '
                          f'limits [{lo}, {hi}]')
    return h


def _gate_homing(where, raw, lo, hi, blocked_reads):
    """method: gate (D-40). No StallGuard, so no driver-type, current or blind-distance
    checks, and the gate may sit anywhere in the range (a continuous joint passes it)."""
    unknown = sorted(set(raw) - GATE_KEYS)
    if unknown:
        stall_only = sorted(set(unknown) & HOMING_KEYS)
        hint = f' ({", ".join(stall_only)}: stall homing only)' if stall_only else ''
        raise ConfigError(f'{where}: unknown {", ".join(unknown)}{hint}')
    missing = sorted(GATE_REQUIRED - set(raw))
    if missing:
        raise ConfigError(f'{where}: missing {", ".join(missing)}')
    d = HomingConfig(0, 0, 0, 0, 0, 0, 0, 0, 0)   # for the defaults
    h = HomingConfig(
        direction=int(raw['direction']), speed=float(raw['speed']),
        fast_speed=float(raw['fast_speed']), accel=float(raw['accel']),
        search=float(raw['search']), stop_at=float(raw['gate_at']),
        backoff=float(raw['backoff']), sgt=0, current_ma=0,
        clearance=float(raw['flag_width']), touches=int(raw.get('touches', d.touches)),
        retouch=float(raw.get('retouch', d.retouch)),
        max_spread=float(raw.get('max_spread', d.max_spread)), method='gate',
        blocked_reads=blocked_reads)
    if h.direction not in (1, -1):
        raise ConfigError(f'{where}: direction must be +1 or -1')
    if not (h.speed > 0 and h.fast_speed > 0 and h.accel > 0 and h.search > 0
            and h.flag_width > 0):
        raise ConfigError(f'{where}: speed, fast_speed, accel, search and flag_width must be '
                          'above 0')
    if min(h.backoff, h.retouch, h.max_spread) < 0:
        raise ConfigError(f'{where}: backoff, retouch and max_spread can\'t be negative')
    if not 0 <= h.touches <= MAX_TOUCHES:
        raise ConfigError(f'{where}: touches must be 0..{MAX_TOUCHES}')
    if h.touches and not h.retouch > 0:
        raise ConfigError(f'{where}: touches need a retouch distance above 0')
    if not lo - 1e-9 <= h.end <= hi + 1e-9:
        raise ConfigError(f'{where}: gate_at - direction x backoff = {h.end:g} is outside the '
                          f'limits [{lo}, {hi}]')
    return h


def _check_blind(j):
    """Each approach must start far enough from the stop to see the stall: the retouch at
    `speed`, the clearance (the joint may start against the stop) at `fast_speed`. Gates
    have no blind distance."""
    h = j.homing
    if h is None or h.method != 'stall':
        return
    where = f'{j.name}: homing'
    if h.touches:
        need = j.blind_distance(h.speed)
        if h.retouch < need:
            raise ConfigError(f'{where}: retouch {h.retouch:g} is shorter than an approach at '
                              f'speed needs to see a stall ({need:.4g}: ramp, settle, learn '
                              'and filter); raise it, or raise accel / lower learn')
    if h.clearance:
        need = j.blind_distance(h.fast_speed)
        if h.clearance < need:
            raise ConfigError(f'{where}: clearance {h.clearance:g} is shorter than the first '
                              f'search needs to see a stall ({need:.4g}); raise it')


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


def move_range(joint):
    """Where the homing cycle may move a joint: its limits, stretched to its homing stop
    (stall homing) so it can go right up to the stop (R pulled in to 0 for Yaw's homing)."""
    lo, hi = joint.min, joint.max
    h = joint.homing
    if h is not None and h.method == 'stall':
        lo, hi = min(lo, h.stop_at), max(hi, h.stop_at)
    return lo, hi


def _home_sequence(raw, joints):
    """home_sequence: a list of 'home <JOINT>', 'move <JOINT> <value|min|max>' (to a position,
    joint units) and 'turn <JOINT> <degrees>' (a revolute joint, by that much from where it
    is). A joint is moved or turned only after the cycle has homed it (its position is unknown
    before). Each joint's position is followed through the cycle (homing ends at its
    homing.end) to check every step against the limits, stretched to the homing stop."""
    usage = ('"home <JOINT>", "move <JOINT> <value|min|max>" or "turn <JOINT> <degrees>"')
    if raw is None:
        return []
    if not isinstance(raw, list):
        raise ConfigError(f'home_sequence must be a list of {usage}')
    by_name = {j.name: j for j in joints}
    steps, where_at = [], {}      # where_at: board name -> its position after the steps so far
    for n, item in enumerate(raw, 1):
        where = f'home_sequence step {n} ({item!r})'
        words = str(item).split()
        if len(words) < 2 or words[0] not in ('home', 'move', 'turn'):
            raise ConfigError(f'{where}: want {usage}')
        kind, name = words[0], words[1].upper()
        j = by_name.get(name)
        if j is None:
            raise ConfigError(f'{where}: no joint {name}; joints are {", ".join(by_name)}')
        if kind == 'home':
            if len(words) != 2:
                raise ConfigError(f'{where}: want "home <JOINT>"')
            if j.homing is None:
                raise ConfigError(f'{where}: {name} has no homing: block')
            where_at[name] = j.homing.end
            steps.append(HomeStep('home', name))
            continue
        if len(words) != 3:
            raise ConfigError(f'{where}: want "{kind} <JOINT> '
                              f'{"<value|min|max>" if kind == "move" else "<degrees>"}"')
        if name not in where_at:
            raise ConfigError(f'{where}: home {name} earlier in the cycle first (its '
                              'position is unknown until then)')
        if kind == 'turn':
            if j.kind != 'revolute':
                raise ConfigError(f'{where}: turn is for revolute joints; use move')
            try:
                value = math.radians(float(words[2]))
            except ValueError:
                raise ConfigError(f'{where}: {words[2]!r} is not a number of degrees')
            target = where_at[name] + value
        elif words[2] in ('min', 'max'):
            value = target = j.min if words[2] == 'min' else j.max
        else:
            try:
                value = target = float(words[2])
            except ValueError:
                raise ConfigError(f'{where}: {words[2]!r} is not a number, min or max')
        lo, hi = move_range(j)
        if not lo - 1e-9 <= target <= hi + 1e-9:
            raise ConfigError(f'{where}: {target:g} is outside [{lo:g}, {hi:g}] (the limits, '
                              'stretched to the homing stop)')
        where_at[name] = target
        steps.append(HomeStep(kind, name, value))
    # After the cycle the board's limits are back: every joint must end inside them.
    for name, value in where_at.items():
        j = by_name[name]
        if not j.min - 1e-9 <= value <= j.max + 1e-9:
            raise ConfigError(f'home_sequence: {name} ends at {value:g}, outside its limits '
                              f'[{j.min:g}, {j.max:g}]: move it back inside before the end')
    return steps


def parse(data, base_dir, path=None, board_joints=None):
    full_steps = int(data.get('full_steps_per_rev', 200))
    blocked = data.get('gate_blocked_reads', 1)
    if blocked not in (0, 1) or isinstance(blocked, bool):
        raise ConfigError(f'gate_blocked_reads must be 1 or 0 (what ENDSTOPS shows with a '
                          f'gate blocked), got {blocked!r}')
    lens, lens_file = {}, None
    if data.get('lens'):
        lens_file = os.path.join(base_dir, data['lens'])
        with open(lens_file) as f:
            lens = yaml.safe_load(f) or {}
    raw_joints = data.get('joints')
    if not isinstance(raw_joints, dict) or not raw_joints:
        raise ConfigError('joints must be a mapping keyed by board name')
    joints = [_joint(str(n), raw or {}, full_steps, lens, blocked)
              for n, raw in raw_joints.items()]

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

    cfg = ArmConfig(joints, lens, full_steps, path, lens_file, jog=_jog(data.get('jog')),
                    home_sequence=_home_sequence(data.get('home_sequence'), joints))
    if board_joints is not None:
        cfg.check_order(board_joints)
    return cfg
