"""Live jogging maths (arm_bridge.jog), on the real arm's URDF and config."""

import math
from pathlib import Path

import numpy as np
import pytest

from arm_bridge.jog import FOCUS, PITCH, R, THETA, YAW, Z, JogGeometry, Jogger, brake_speed, \
    jog_limits
from arm_bridge.planner import load_config

camera_path_ik = pytest.importorskip('camera_path_ik.arm_model')
robot_description = pytest.importorskip('arm_description_v2').robot_description

HERE = Path(__file__).resolve().parent
CONFIG = HERE.parent.parent / 'arm_config' / 'config' / 'arm.yaml'
DT = 0.02


@pytest.fixture(scope='module')
def model():
    return camera_path_ik.ArmModel.from_urdf(
        robot_description(arm_config_dir=CONFIG.parent))


@pytest.fixture
def jogger(model):
    config = load_config(CONFIG)
    j = Jogger(JogGeometry.from_model(model), jog_limits(config, model), DT)
    j.start([0.5, 0.0, 0.12, 0.3, 0.0, 1.0])  # Theta, Z, R, Yaw, Pitch, Focus
    return j


def wrist(jogger):
    g, q = jogger.g, jogger.q
    phi, rho = g.phi(q[THETA]), g.rho(q[R])
    return np.array([rho * math.cos(phi), rho * math.sin(phi)])


def run(jogger, request, seconds):
    """Step for `seconds`; returns the joint targets and velocities after each step."""
    qs, qds = [], []
    for _ in range(round(seconds / DT)):
        qs.append(jogger.step(request))
        qds.append(list(jogger.qd))
    return qs, qds


def camera_look(model, q):
    _, look = model.camera_pose(q[:5])
    return look


def test_brake_speed_stops_on_the_limit():
    a, d = 2.0, 0.37
    v = brake_speed(d, a, DT)
    travelled = 0.0
    while v > 0:
        travelled += v * DT
        v -= a * DT
    assert travelled == pytest.approx(d, abs=a * DT * DT)   # within one step's rounding
    assert brake_speed(-0.1, a, DT) == 0.0


def test_straight_line_stays_straight(jogger):
    start = wrist(jogger)
    points = []
    steps = 40                                # 0.8 s: inside R's 200 mm
    for _ in range(steps):
        jogger.step([-1, 0, 0, 0, 0, 0])      # -x: away from the Theta axis, from this pose
        points.append(wrist(jogger))
    points = np.array(points)
    assert np.max(np.abs(points[:, 1] - start[1])) < 1e-4    # y stays put (< 0.1 mm)
    # 0.1 m/s lateral speed, reached at the 0.3 m/s^2 lateral accel (camera limits).
    reach = 0.1 / 0.3
    assert start[0] - points[-1, 0] == pytest.approx(0.1 * (steps * DT - reach / 2), abs=1e-3)


def start_line(jogger, x0, y0):
    """Put the wrist at (x0, y0), standing still, camera heading 0."""
    g = jogger.g
    jogger.start([math.atan2(y0, x0) - g.phi_ref, 0.0, g.r_for(math.hypot(x0, y0)),
                  0.0, 0.0, 1.0])


EDGE = 0.17    # crossings run x = -EDGE..EDGE: inside R's reach (wrist 35..220 mm out)


def cross_the_reach(jogger, offset):
    """Drive +x across the reach from x = -EDGE, passing `offset` from the Theta axis.
    Returns the wrist points and the joint velocities after each step."""
    start_line(jogger, -EDGE, offset)
    points, qds = [], []
    while not points or points[-1][0] < EDGE:
        jogger.step([1, 0, 0, 0, 0, 0])
        points.append(wrist(jogger))
        qds.append(list(jogger.qd))
        assert len(points) < 1000
    return np.array(points), qds


def speeds(points):
    return np.linalg.norm(np.diff(points, axis=0), axis=1) / DT


def assert_joint_accels_hold(jogger, qds, slack=1.02):
    prev = [0.0] * 6
    for qd in qds:
        for i in range(6):
            assert abs(qd[i] - prev[i]) <= jogger.lim.accel[i] * DT * slack, (i, qd[i], prev[i])
        prev = qd


def test_constant_speed_across_the_reach(jogger):
    """The speed limit is on the camera: crossing the reach 10 cm from the Theta axis keeps
    the full 0.1 m/s the whole way (the joint caps used to slow it toward the middle)."""
    points, qds = cross_the_reach(jogger, 0.10)
    v = speeds(points)
    cruising = v[round(0.4 / DT):]                       # past the 0.33 s ramp up
    assert np.allclose(cruising, 0.1, atol=1e-6)
    assert np.max(np.abs(points[:, 1] - 0.10)) < 1e-6    # dead straight
    assert_joint_accels_hold(jogger, qds)


def test_slows_only_where_the_joints_need_it_and_stays_straight(jogger):
    """Passing 4 cm from the Theta axis (R's 1 cm min keeps the wrist about 3.5 cm out) needs more
    of Theta/Yaw than max_accel allows at 0.1 m/s: it slows along the line around the middle,
    and the line stays straight."""
    points, qds = cross_the_reach(jogger, 0.04)
    v = speeds(points)
    assert np.max(np.abs(points[:, 1] - 0.04)) < 1e-5
    assert v.min() < 0.07
    middle = np.abs(points[1:, 0]) < 0.03
    far = np.abs(points[1:, 0]) > 0.15
    assert v[middle].max() < 0.09
    assert np.allclose(v[far & (np.arange(len(v)) > 0.4 / DT)], 0.1, atol=1e-6)
    assert_joint_accels_hold(jogger, qds)
    for qd in qds:
        for i in range(6):
            assert abs(qd[i]) <= jogger.lim.vmax[i] + 1e-9


def test_lateral_accel_is_one_vector_limit(jogger):
    """Reversing or turning at full speed: the x/y velocity changes by at most the lateral
    accel each step, whichever way it turns."""
    start_line(jogger, -0.12, 0.08)
    a = jogger.lim.cam_accel[0]
    prev = np.zeros(2)
    for request in ([1, 0], [-1, 0], [0, 1], [0.7, -0.7], [0, 0]):
        for _ in range(round(1.0 / DT)):
            jogger.step(request + [0, 0, 0, 0])
            v = np.array(jogger.cam[:2])
            assert np.linalg.norm(v - prev) <= a * DT * 1.001
            assert np.linalg.norm(v) <= jogger.lim.speed[0] + 1e-9
            prev = v


def test_pan_gives_way_to_the_heading_lock_near_the_axis(jogger):
    """Panning hard while passing close to the axis: Yaw stays within its limits."""
    start_line(jogger, -EDGE, 0.03)
    prev = 0.0
    for k in range(round(5.0 / DT)):
        jogger.step([1, 0, 0, 1 if (k // 25) % 2 else -1, 0, 0])
        yaw = jogger.qd[YAW]
        assert abs(yaw) <= jogger.lim.vmax[YAW] + 1e-9
        # 5%: the planned velocities hold max_accel exactly; the targets are converted from
        # x/y exactly, which near the axis (a 20 ms step is a few % of the radius) differs
        # from the planned rate by about 2%.
        assert abs(yaw - prev) <= jogger.lim.accel[YAW] * DT * 1.05
        prev = yaw


def test_heading_lock_keeps_the_camera_pointing_the_same_way(jogger, model):
    look = camera_look(model, jogger.q)
    for request in ([1, 0, 0, 0, 0, 0], [0, 1, 0, 0, 0, 0], [-0.7, -0.7, 0, 0, 0, 0],
                    [0, 0, 0, 0, 0, 0]):
        for q in run(jogger, request, 1.0)[0]:
            assert np.allclose(camera_look(model, q), look, atol=1e-9)


def test_pan_turns_the_camera_and_nothing_else(jogger, model):
    before = list(jogger.q)
    qs, _ = run(jogger, [0, 0, 0, 1, 0, 0], 0.5)
    q = qs[-1]
    assert q[THETA] == before[THETA] and q[R] == before[R]
    look0, look1 = camera_look(model, before), camera_look(model, q)
    turned = math.atan2(look1[1], look1[0]) - math.atan2(look0[1], look0[0])
    assert turned == pytest.approx(q[YAW] - before[YAW]) and turned > 0   # counterclockwise


def test_accelerations_and_speed_limits_hold(jogger):
    lim = jogger.lim
    prev = [0.0] * 6
    for request in ([1, 0.3, 1, 1, -1, 1], [-1, 0, -1, -1, 1, -1], [0] * 6):
        _, qds = run(jogger, request, 1.0)
        for qd in qds:
            for i in range(6):
                assert abs(qd[i]) <= lim.vmax[i] + 1e-9, (i, qd[i])
                assert abs(qd[i] - prev[i]) <= lim.accel[i] * DT * 1.02, (i, qd[i], prev[i])
            prev = qd
            cam = jogger.cam
            assert math.hypot(cam[0], cam[1]) <= lim.speed[0] + 1e-9
            for k, i in ((2, 1), (3, 2), (4, 3), (5, 4)):     # z, pan, tilt, focus
                assert abs(cam[k]) <= lim.speed[i] + 1e-9, (k, cam[k])


def test_stops_when_the_request_goes_to_zero(jogger):
    run(jogger, [0, 1, 0, 0, 0, 0], 1.0)
    assert jogger.moving
    run(jogger, [0] * 6, 0.5)       # x/y need 0.33 s to stop at 0.3 m/s^2
    assert not jogger.moving
    q = list(jogger.q)
    run(jogger, [0] * 6, 0.2)
    assert jogger.q == q


def test_joints_never_pass_their_limits(jogger):
    lim = jogger.lim
    for request in ([0, 0, 1, 0, 0, 1], [0, 0, -1, 0, 0, -1], [1, 1, 0, 0, 0, 0],
                    [-1, -1, 0, 0, 0, 0]):
        for q in run(jogger, request, 8.0)[0]:
            for i in range(6):
                assert lim.lower[i] - 1e-12 <= q[i] <= lim.upper[i] + 1e-12, (i, q[i])
    # Pushed into the bottom of Z and the infinity end of Focus, it ends right on them.
    assert jogger.q[Z] == pytest.approx(lim.lower[Z], abs=1e-4)
    assert jogger.q[FOCUS] == pytest.approx(lim.lower[FOCUS], abs=1e-4)


def test_a_joint_outside_its_limits_is_not_snapped_back(jogger):
    # R parked at 0 (under its 1 cm min, e.g. by a stopped Home all) and Pitch past its max.
    # Clamping them at the start would jump them back in one 20 ms segment, far over their
    # max_velocity (the board refuses that as TOO_FAST): they may only move back inward.
    lim = jogger.lim
    start = [0.5, 0.1, lim.lower[R] - 0.01, 0.3, lim.upper[PITCH] + 0.2, 1.0]
    jogger.start(start)
    assert jogger.outside_limits() == [R, PITCH]
    qs, qds = run(jogger, [0, 0, 1, 0, 0, 0], 1.0)           # Z only: R and Pitch stay put
    assert qs[-1][R] == start[R] and qs[-1][PITCH] == start[PITCH]
    qs, qds = run(jogger, [0, 0, 0, 0, 1, 0], 1.0)           # tilt up: Pitch can't go further
    assert max(q[PITCH] for q in qs) <= start[PITCH]
    qs, qds = run(jogger, [0, 0, 0, 0, -1, 0], 3.0)          # tilt down: back in, smoothly
    for qd in qds:
        assert abs(qd[PITCH]) <= lim.vmax[PITCH] * 1.0001
    assert qs[-1][PITCH] < lim.upper[PITCH]
    run(jogger, [0, 0, 0, 0, 1, 0], 3.0)                     # once in, the limit holds again
    assert jogger.q[PITCH] == pytest.approx(lim.upper[PITCH], abs=1e-4)
    assert jogger.outside_limits() == [R]


def test_slides_around_the_reach_ring(jogger):
    lim = jogger.lim
    run(jogger, [1, 0, 0, 0, 0, 0], 8.0)                     # out to the ring
    assert jogger.q[R] == pytest.approx(lim.upper[R], abs=1e-4)
    theta = jogger.q[THETA]
    # Push outward and sideways: R stays on the ring, Theta keeps turning.
    out = wrist(jogger) / np.linalg.norm(wrist(jogger))
    side = np.array([-out[1], out[0]])
    push = 0.7 * out + 0.7 * side
    qs, _ = run(jogger, [push[0], push[1], 0, 0, 0, 0], 1.0)
    assert all(q[R] <= lim.upper[R] + 1e-12 for q in qs)
    assert jogger.q[THETA] - theta > 0.1


def test_theta_keeps_turning_past_pi(jogger):
    """Circling the base: Theta is unwrapped, so it passes +pi instead of jumping back."""
    thetas = [jogger.q[THETA]]
    for _ in range(1500):
        out = wrist(jogger) / np.linalg.norm(wrist(jogger))
        jogger.step([-out[1], out[0], 0, 0, 0, 0])            # always counterclockwise
        thetas.append(jogger.q[THETA])
    assert all(b >= a - 1e-12 for a, b in zip(thetas, thetas[1:]))
    assert thetas[-1] > math.pi + 0.5


def test_diagonal_is_no_faster_than_straight(jogger):
    start = wrist(jogger)
    run(jogger, [1, 1, 0, 0, 0, 0], 2.0)
    assert np.linalg.norm(wrist(jogger) - start) < 0.1 * 2.0


def test_tilt_and_focus_map_straight_through(jogger):
    before = list(jogger.q)
    run(jogger, [0, 0, 0, 0, 1, -1], 1.0)
    assert jogger.q[PITCH] > before[PITCH] and jogger.q[FOCUS] < before[FOCUS]
    assert jogger.q[THETA] == before[THETA] and jogger.q[YAW] == before[YAW]
