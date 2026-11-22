"""Joint units <-> steps, and turning a timed joint path into board segments.

No ROS and no serial port here, so it can be tested on its own.
"""

import math

import arm_config
from arm_config import ArmConfig, JointConfig  # noqa: F401  (re-exported)

from arm_bridge.protocol import JOINTS, MAX_SEGMENT_US

SEGMENT_PERIOD = 0.02    # s; the move to the start is sampled at this rate
MIN_MOVE_TIME = 0.2      # s; shortest move to the start
MERGE_BELOW_US = 5000    # a segment shorter than this is merged into the one before


class PlanError(Exception):
    """The path can't be run; the message says why, for the user."""


def load_config(path=None):
    """arm_config's arm.yaml (or `path`), checked against the protocol's joint order."""
    return arm_config.load(path, board_joints=JOINTS)


def reorder(config, names, positions):
    """Positions given for `names` (URDF names, any order) -> board order."""
    try:
        return config.reorder(names, positions)
    except KeyError as e:
        raise PlanError(f'path has no position for {e.args[0]}') from None


def _check_limits(config, q, where):
    for j, v in zip(config.joints, q):
        if not j.min - 1e-9 <= v <= j.max + 1e-9:
            raise PlanError(f'{where}: {j.urdf_name} = {v:.4f} {j.unit} is outside '
                            f'its limits [{j.min}, {j.max}]')


def move_time(config, start, end, scale=1.0):
    """Time for a smooth move (smoothstep) from start to end, respecting every joint's
    max_velocity and max_accel times `scale`. Smoothstep peaks at 1.5x the average speed and
    has a peak acceleration of 6 d / T^2."""
    t = MIN_MOVE_TIME
    for j, a, b in zip(config.joints, start, end):
        d = abs(b - a)
        t = max(t, 1.5 * d / (j.max_velocity * scale), math.sqrt(6 * d / (j.max_accel * scale)))
    return t


def plan_move(config, start, end, scale=1.0):
    """Points [(time, q)] of a smooth move, starting after `start` and ending at `end`."""
    duration = move_time(config, start, end, scale)
    count = max(1, math.ceil(duration / SEGMENT_PERIOD))
    points = []
    for i in range(1, count + 1):
        s = i / count
        s = s * s * (3 - 2 * s)
        points.append((duration * i / count, [a + (b - a) * s for a, b in zip(start, end)]))
    return points


def plan_run(config, start_steps, times, positions, move_scale=1.0):
    """Turn a timed path (board order, joint units) into segments.

    Moves from start_steps to the path's first point (at move_scale of the joints' speed and
    acceleration limits), then follows the path. A single point is just the move. Returns
    (segments, move_duration, path_duration), where each segment is (dur_us, steps).
    Raises PlanError if the path is outside the limits or too fast.
    """
    if not times:
        raise PlanError('there is no path to run (nothing reachable?)')
    for i, q in enumerate(positions):
        _check_limits(config, q, f'point {i + 1}')
    for i in range(1, len(times)):
        dt = times[i] - times[i - 1]
        if dt <= 0:
            continue
        for j, a, b in zip(config.joints, positions[i - 1], positions[i]):
            speed = abs(b - a) / dt
            if speed > j.max_velocity * 1.001:
                raise PlanError(
                    f'point {i + 1} at {times[i]:.2f} s: {j.urdf_name} needs '
                    f'{speed:.3f} {j.unit}/s, max is {j.max_velocity} '
                    f'(slow the path down or lower the speed)')

    start = config.to_units(start_steps)
    move = plan_move(config, start, positions[0], move_scale)
    move_duration = move[-1][0]
    # The path's own times, shifted to start when the move ends.
    t0 = times[0]
    timed = move + [(move_duration + t - t0, q) for t, q in zip(times[1:], positions[1:])]

    segments = []
    last_us = 0
    for t, q in timed:
        t_us = round(t * 1e6)
        dur = t_us - last_us
        if dur <= 0:
            continue
        steps = config.to_steps(q)
        if dur < MERGE_BELOW_US and segments:
            prev_dur, _ = segments.pop()
            dur += prev_dur
        # A long hold or slow move: split so no segment exceeds the board's maximum.
        parts = math.ceil(dur / MAX_SEGMENT_US)
        if parts > 1:
            prev = segments[-1][1] if segments else list(start_steps)
            for k in range(1, parts):
                f = k / parts
                segments.append((dur // parts,
                                 [round(a + (b - a) * f) for a, b in zip(prev, steps)]))
            dur -= (dur // parts) * (parts - 1)
        segments.append((dur, steps))
        last_us = t_us
    return segments, move_duration, timed[-1][0] - move_duration
