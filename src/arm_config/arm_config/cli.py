"""Console scripts for checking arm.yaml by eye and for driving the board by hand."""

import argparse
import sys

from arm_config import ConfigError, load


def _load(description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument('config', nargs='?', help='arm.yaml (default: the installed one)')
    args = parser.parse_args()
    try:
        return load(args.config)
    except (ConfigError, OSError) as e:
        sys.exit(f'arm_config: {e}')


def show():
    """Each joint's computed steps_per_unit, limits in units and steps, and max_rate."""
    cfg = _load(show.__doc__)
    print(f'{cfg.path}  (lens: {cfg.lens.get("name", "-")})')
    for j in cfg.joints:
        lo, hi = j.step_limits()
        limits = (f'continuous (yaml {j.limit_min:g}..{j.limit_max:g})' if j.continuous
                  else f'{j.min:g}..{j.max:g}')
        print(f'\n{j.name} ({j.urdf_name}, {j.kind})')
        print(f'  steps_per_unit {j.steps_per_unit:.2f} /{j.unit}   '
              f'{j.microsteps} microsteps, {j.transmission}')
        print(f'  limits {limits} {j.unit}  = steps {lo}..{hi}   home {j.home:g}')
        print(f'  max_velocity {j.max_velocity:g} {j.unit}/s  max_accel {j.max_accel:g}  '
              f'max_rate {j.max_rate()} steps/s')
        for d in j.drivers:
            print(f'  driver {d.name}: slot {d.slot} {d.type} {d.run_current_ma} mA'
                  f'{"  inverted" if d.invert_dir else ""}')
    units = {'lateral': 'm', 'z': 'm', 'pan': 'rad', 'tilt': 'rad', 'focus': 'rad'}
    print('\njog (camera limits): ' + ('none (live jogging unavailable)' if cfg.jog is None
                                       else ''))
    for name, unit in units.items() if cfg.jog else ():
        a = getattr(cfg.jog, name)
        print(f'  {name:8s} {a.speed:g} {unit}/s  {a.accel:g} {unit}/s^2')


def lines(cfg):
    """The DRIVER, COMMIT and LIMITS requests that configure the board (protocol v3), with
    '-' as the sequence number, as typed by hand."""
    rows = cfg.driver_rows()
    out = ['- DRIVER ' + ' '.join(str(v) for v in row) for row in rows]
    out.append(f'- COMMIT {len(rows)}')
    for j in cfg.joints:
        lo, hi = j.step_limits()
        out.append(f'- LIMITS {j.name} {lo} {hi} {j.max_rate()}')
    return out


def board_lines():
    """Print the lines to paste into a serial terminal to configure the board by hand."""
    print('\n'.join(lines(_load(board_lines.__doc__))))
