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
    j.start([0.5, 0.0, 0.2, 0.3, 0.0, 1.0])   # Theta, Z, R, Yaw, Pitch, Focus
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
    for _ in range(100):
        jogger.step([-1, 0, 0, 0, 0, 0])      # -x: away from the Theta axis, from this pose
        points.append(wrist(jogger))
    points = np.array(points)
    assert np.max(np.abs(points[:, 1] - start[1])) < 1e-4    # y stays put (< 0.1 mm)
    # 0.1 m/s cap. Only cos(0.5) of the motion is along R (wrist at 0.5 rad from -x), so
    # R's 0.3 m/s^2 reaches full speed in 0.1 cos(0.5) / 0.3 s.
    reach = 0.1 * math.cos(0.5) / 0.3
    assert start[0] - points[-1, 0] == pytest.approx(0.1 * (2 - reach / 2), abs=2e-3)


def test_slows_down_near_the_theta_axis(jogger):
    """Passing close to the Theta axis needs Theta to turn fast; its cap slows the wrist."""
    _, qds = run(jogger, [1, 0, 0, 0, 0, 0], 2.0)   # +x passes near the axis from this pose
    assert max(abs(qd[THETA]) for qd in qds) <= jogger.lim.cap[THETA] * 1.02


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


def test_accelerations_and_speed_caps_hold(jogger):
    lim = jogger.lim
    prev = [0.0] * 6
    for request in ([1, 0.3, 1, 1, -1, 1], [-1, 0, -1, -1, 1, -1], [0] * 6):
        _, qds = run(jogger, request, 1.0)
        for qd in qds:
            for i in range(6):
                assert abs(qd[i]) <= lim.cap[i] * 1.02, (i, qd[i])
                assert abs(qd[i] - prev[i]) <= lim.accel[i] * DT * 1.05, (i, qd[i], prev[i])
            prev = qd


def test_stops_when_the_request_goes_to_zero(jogger):
    run(jogger, [0, 1, 0, 0, 0, 0], 1.0)
    assert jogger.moving
    run(jogger, [0] * 6, 0.5)       # R/Z need 0.33 s to stop at 0.3 m/s^2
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
