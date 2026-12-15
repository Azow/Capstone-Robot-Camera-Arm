import math
import os
import threading
import time
from dataclasses import replace
from pathlib import Path

import pytest

from arm_bridge import protocol as p
from arm_bridge.bridge import ArmBridge
from arm_bridge.fake_board import BoardSim, serve
from arm_bridge.planner import PlanError, load_config, plan_run

CONFIG = Path(__file__).resolve().parents[2] / 'arm_config' / 'config' / 'arm.yaml'


@pytest.fixture
def config():
    return load_config(CONFIG)


def _driver_table():
    """The DRIVER and COMMIT lines for arm_config's table, hand-typed style."""
    rows = load_config(CONFIG).driver_rows()
    return ['DRIVER ' + ' '.join(str(v) for v in row) for row in rows] + [f'COMMIT {len(rows)}']


def _ready_sim():
    sim = BoardSim()
    for line in ['HELLO', *_driver_table(), 'LIMITS THETA -8000 8000 4000', 'LIMITS Z -60000 0 9000',
                 'LIMITS R -32000 0 9000', 'LIMITS YAW -2000 2000 2000',
                 'LIMITS PITCH -1000 1000 2000', 'LIMITS FOCUS 0 13000 9000', 'ENABLE',
                 'SETPOS 0 0 0 0 0 0']:
        assert ' OK ' in sim.handle(line, 0.0)[0], line
    return sim


# ----- protocol --------------------------------------------------------------

def test_reply_round_trip():
    reply = p.parse_line(p.format_ok(7, 12, state='IDLE', pos='1,2,3,4,5,6'))
    assert (reply.seq, reply.ok, reply.free) == ('7', True, 12)
    assert p.parse_positions(reply.values['pos']) == [1, 2, 3, 4, 5, 6]
    err = p.parse_line(p.format_err(8, p.TOO_FAST, 3, 'THETA needs 9000 steps/s'))
    assert (err.ok, err.code, err.free, err.message) == (False, p.TOO_FAST, 3,
                                                         'THETA needs 9000 steps/s')
    event = p.parse_line(p.format_event(p.FAULT, code='HOME_FAILED'))
    assert event == p.Event('FAULT', {'code': 'HOME_FAILED'})


def test_hand_typed_request_has_no_seq():
    assert p.parse_request('status') == ('-', 'STATUS', [])
    assert p.parse_request('12 SEG 20000 1 2 3 4 5 6')[:2] == ('12', 'SEG')


# ----- fake board ------------------------------------------------------------

def test_motion_needs_limits_homing_and_enable():
    sim = BoardSim()
    assert 'NOT_CONFIGURED' in sim.handle('1 SEG 20000 0 0 0 0 0 0', 0)[0]
    for line in _driver_table():
        assert ' OK ' in sim.handle(line, 0)[0], line
    assert 'NO_LIMITS' in sim.handle('1 SEG 20000 0 0 0 0 0 0', 0)[0]
    sim = _ready_sim()
    sim.handle('DISABLE', 0)
    assert 'NOT_HOMED' in sim.handle('1 SEG 20000 0 0 0 0 0 0', 0)[0]


# ----- fake board: protocol v3 driver table ------------------------------------

def test_not_configured_until_commit():
    sim = BoardSim()
    hello = p.parse_line(sim.handle('1 HELLO', 0)[0])
    assert hello.values['proto'] == '3' and hello.values['configured'] == '0'
    assert hello.values['joints'] == ','.join(p.JOINTS)
    for line in ['ENABLE', 'LIMITS Z 0 10 100', 'SETPOS 0 0 0 0 0 0', 'GO', 'HOME Z',
                 'HOMECFG Z 1 3200 8000 40000 36000 36000 400 0 1600',
                 'HOMESG Z 0 1600 40 3 2 16 3 40', 'HOMEGATE YAW 1 3 20',
                 'SGSCAN R 100 3200 40000 1100 0 1',
                 'STALLSEEK FOCUS 100 1000 30 200']:
        assert 'NOT_CONFIGURED' in sim.handle(line, 0)[0], line
    for line in ['STATUS', 'PING', 'STOP', 'CLEAR', 'DISABLE']:
        assert ' OK ' in sim.handle(line, 0)[0], line
    for line in _driver_table():
        assert ' OK ' in sim.handle(line, 0)[0], line
    assert p.parse_line(sim.handle('HELLO', 0)[0]).values['configured'] == '1'


def test_identical_table_recommits_and_a_different_one_is_refused():
    sim = _ready_sim()
    sim.handle('HELLO', 0)
    for line in _driver_table():
        assert ' OK ' in sim.handle(line, 0)[0], line
    sim.handle('HELLO', 0)
    table = _driver_table()
    table[0] = table[0].replace(' 2000 ', ' 1900 ')    # THETA's current
    for line in table[:-1]:
        sim.handle(line, 0)
    assert 'BAD_STATE' in sim.handle(table[-1], 0)[0]


def test_hello_drops_an_uncommitted_table():
    sim = BoardSim()
    table = _driver_table()
    sim.handle(table[0], 0)
    sim.handle('HELLO', 0)
    for line in table[1:-1]:
        sim.handle(line, 0)
    assert 'count 7, but 6' in sim.handle(table[-1], 0)[0]


@pytest.mark.parametrize('change, message', [
    (lambda t: t[:1] + [t[1].replace(' 6 ', ' 7 ')] + t[2:], 'both on slot 7'),
    (lambda t: [row for row in t if ' R R ' not in row][:-1] + ['COMMIT 6'], 'R has no driver'),
    (lambda t: t[:2] + [t[2].replace(' 2000 16', ' 2000 8')] + t[3:], 'same current and'),
])
def test_commit_checks_the_table(change, message):
    sim = BoardSim()
    lines = change(_driver_table())
    for line in lines[:-1]:
        assert ' OK ' in sim.handle(line, 0)[0], line
    reply = sim.handle(lines[-1], 0)[0]
    assert 'BAD_ARGS' in reply and message in reply
    assert not sim.configured


@pytest.mark.parametrize('line, message', [
    ('DRIVER FOCUS FOCUS 2 2209 0 1000 12', 'microsteps'),
    ('DRIVER FOCUS FOCUS 2 2209 0 1800 16', 'current 50..1750'),
    ('DRIVER FOCUS FOCUS 9 2209 0 1000 16', 'slot 0..7'),
    ('DRIVER FOCUS FOCUS 2 2130 0 1000 16', 'type'),
    ('DRIVER LONGNAME FOCUS 2 2209 0 1000 16', 'name'),
    ('DRIVER FOCUS LENS 2 2209 0 1000 16', 'DRIVER <name>'),
])
def test_driver_checks_each_row(line, message):
    reply = BoardSim().handle(line, 0)[0]
    assert 'BAD_ARGS' in reply and message in reply


def test_segment_checks():
    sim = _ready_sim()
    assert 'OUT_OF_LIMITS' in sim.handle('1 SEG 20000 9000 0 0 0 0 0', 0)[0]
    assert 'TOO_FAST' in sim.handle('2 SEG 20000 100 0 0 0 0 0', 0)[0]     # 5000 steps/s
    assert ' OK q=63' in sim.handle('3 SEG 20000 50 0 0 0 0 0', 0)[0]      # 2500 steps/s


def test_plays_segments_and_reports_done():
    sim = _ready_sim()
    sim.handle('1 SEG 100000 100 0 0 0 0 0', 0.0)
    sim.handle('2 SEG 100000 200 0 0 0 0 0', 0.0)
    sim.handle('3 END', 0.0)
    sim.handle('4 GO', 0.0)
    for t in (0.05, 0.1, 0.15):
        sim.handle('PING', t)
        assert sim.update(t) == []
    assert sim.pos[0] == pytest.approx(150)
    assert 'seg=2' in sim.handle('STATUS', 0.15)[0]
    assert sim.update(0.21) == ['! DONE\n']
    assert sim.state == p.IDLE and sim.pos[0] == 200


def test_underrun_ramps_down_and_stays_in_limits():
    sim = _ready_sim()
    sim.handle('1 SEG 100000 300 0 0 0 0 0', 0.0)   # 3000 steps/s
    sim.handle('2 GO', 0.0)
    sim.update(0.1)                                # queue empty, no END
    assert sim.state == p.STOPPING
    sim.handle('PING', 0.15)
    assert sim.update(0.25) == ['! UNDERRUN\n']
    # Ramped from 3000 steps/s to 0 over 0.1 s: 150 steps further.
    assert sim.pos[0] == pytest.approx(450)


def test_watchdog_stops_a_silent_run():
    sim = _ready_sim()
    sim.handle('1 SEG 1000000 1000 0 0 0 0 0', 0.0)
    sim.handle('2 GO', 0.0)
    sim.update(0.2)
    assert sim.state == p.RUNNING
    sim.update(0.3)                                # 0.3 s since the last line
    assert sim.state == p.STOPPING
    assert sim.update(0.5) == ['! WATCHDOG\n']


def test_stop_clears_the_queue():
    sim = _ready_sim()
    for i in range(5):
        sim.handle(f'{i + 1} SEG 100000 {50 * (i + 1)} 0 0 0 0 0', 0.0)
    sim.handle('6 GO', 0.0)
    assert ' OK q=64' in sim.handle('7 STOP', 0.05)[0]
    assert sim.update(0.2) == ['! STOPPED\n']
    assert sim.state == p.IDLE and sim.pos[0] < 100


# ----- planner ---------------------------------------------------------------

def test_plan_moves_to_start_then_follows_path(config):
    times = [0.0, 0.02, 0.04]
    path = [[0.1, 0.2, 0.15, 0.0, 0.0, 0.0], [0.11, 0.2, 0.15, 0.0, 0.0, 0.0],
            [0.12, 0.2, 0.15, 0.0, 0.0, 0.0]]
    home = [0] * 6
    segments, move, duration = plan_run(config, home, times, path)
    assert duration == pytest.approx(0.04)
    assert sum(d for d, _ in segments) == round((move + 0.04) * 1e6)
    assert segments[-1][1] == config.to_steps(path[-1])
    assert all(p.MIN_SEGMENT_US <= d <= p.MAX_SEGMENT_US for d, _ in segments)
    # The move to the start obeys every joint's speed limit.
    prev = home
    for d, steps in segments:
        for j, a, b in zip(config.joints, prev, steps):
            assert abs(b - a) * 1e6 / d <= j.max_rate()
        prev = steps


def test_plan_refuses_a_path_that_is_too_fast(config):
    times = [0.0, 0.02]
    path = [[0.0, 0.2, 0.15, 0.0, 0.0, 0.0], [0.2, 0.2, 0.15, 0.0, 0.0, 0.0]]   # Theta at 10 rad/s
    with pytest.raises(PlanError, match='Theta needs 10.000 rad/s'):
        plan_run(config, [0] * 6, times, path)


def test_plan_keeps_focus_inside_the_lens_stops(config):
    times = [0.0, 0.02]
    path = [[0.0, 0.2, 0.15, 0.0, 0.0, 0.0], [0.0, 0.2, 0.15, 0.0, 0.0, 6.0]]   # past 300 deg
    with pytest.raises(PlanError, match='Focus = 6.0000 rad is outside'):
        plan_run(config, [0] * 6, times, path)
    path[1][5] = 0.1   # 5 rad/s of focus ring, max 3
    with pytest.raises(PlanError, match='Focus needs 5.000 rad/s'):
        plan_run(config, [0] * 6, times, path)


def test_plan_splits_long_holds(config):
    start = config.to_steps([0.0, 0.26, 0.19, 0.0, 0.0, 0.0])
    times = [0.0, 2.5]
    path = [[0.0, 0.26, 0.19, 0.0, 0.0, 0.0]] * 2
    segments, _, _ = plan_run(config, start, times, path)
    assert all(d <= p.MAX_SEGMENT_US for d, _ in segments)


# ----- bridge + fake board over a pseudo-terminal ---------------------------

def _wait_for(link):
    for _ in range(200):
        if os.path.exists(link):
            return
        time.sleep(0.01)
    raise AssertionError(f'{link} never appeared')


@pytest.fixture
def board(tmp_path):
    """The Python fake board on a pseudo-terminal. Yields its link."""
    link = str(tmp_path / 'octopus')
    sim = BoardSim(home_speedup=20)
    threading.Thread(target=serve, args=(link, sim), daemon=True).start()
    _wait_for(link)
    yield link


def _poll_until(bridge, condition, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        bridge.poll()
        if condition():
            return
        time.sleep(0.02)
    raise AssertionError(f'timed out; last message: {bridge.message!r}')


def test_bridge_homes_and_runs_a_path(config, board):
    link = board
    bridge = ArmBridge(config, link, log=lambda m: None)
    _poll_until(bridge, lambda: bridge.connected and bridge.board)
    assert bridge.board['limits'] == '1'

    ok, message = bridge.start_run([0.0], [[0.0] * 6])
    assert not ok and 'Enable' in message
    assert bridge.enable(True)[0]
    assert bridge.homeable == ['THETA', 'Z', 'R', 'YAW', 'PITCH', 'FOCUS']
    assert bridge.home('Theta')[0]                 # to its optical gate (D-40)
    _poll_until(bridge, lambda: bridge.message.startswith('Theta homed: found its gate'))
    assert '3 touches within' in bridge.message and 'StallGuard' not in bridge.message
    assert bridge.positions[0] == pytest.approx(config.joint('THETA').homing.end, abs=2e-4)
    assert bridge.home('Z')[0]
    _poll_until(bridge, lambda: bridge.message.startswith('Z homed'))
    assert 'Set home here' in bridge.message        # the others aren't known yet
    assert bridge.home('R')[0]
    _poll_until(bridge, lambda: bridge.message.startswith('R homed'))
    assert '3 touches within' in bridge.message
    bridge.sg_events = []
    assert bridge.home('FOCUS', trace=True)[0]
    _poll_until(bridge, lambda: bridge.message.startswith('Focus homed'))
    assert any(e.name == p.SG for e in bridge.sg_events)
    bridge.sg_events = None
    assert bridge.board['found'] == '1,1,1,0,0,1' and bridge.board['homed'] == '0'
    # Stall homing finds the stop to a full step (16 microsteps = 0.2 mm on Z).
    assert bridge.positions[1] == pytest.approx(config.joint('Z').homing.end, abs=2.5e-4)
    assert bridge.positions[2] == pytest.approx(config.joint('R').homing.end)
    assert bridge.assume_homed()[0] and 'kept Theta, Z, R, Focus' in bridge.message
    _poll_until(bridge, lambda: bridge.board.get('homed') == '1')
    assert bridge.board['found'] == '1,1,1,0,0,1'   # they stayed where homing put them
    assert bridge.positions[1] == pytest.approx(config.joint('Z').homing.end, abs=2.5e-4)

    # A slow sweep of Theta and Pitch, sampled every 20 ms like camera_path_ik.
    times = [i * 0.02 for i in range(51)]
    path = [[0.4 * t, 0.0, 0.05, 0.0, -0.5 * t, 1.5 * t] for t in times]
    ok, message = bridge.start_run(times, path)
    assert ok, message
    _poll_until(bridge, lambda: bridge.message == 'Path finished')
    assert bridge.run is None
    assert bridge.positions[0] == pytest.approx(0.4, abs=1e-3)
    assert bridge.positions[4] == pytest.approx(-0.5, abs=3e-3)
    assert bridge.positions[5] == pytest.approx(1.5, abs=1e-3)   # Focus


def _r_where_homing_leaves_it(bridge, config):
    """assume_homed counts every joint at 0, which is outside R's limits (min 5 mm: only
    homing goes under it), and the board moves nothing out there: put R where homing
    leaves it."""
    r = config.joint('R')
    assert bridge.link.check('SETPOS', 0, 0, r.to_steps(r.homing.end), 0, 0, 0)
    bridge._read_status()


def test_bridge_stop_mid_run(config, board):
    link = board
    bridge = ArmBridge(config, link, log=lambda m: None)
    _poll_until(bridge, lambda: bridge.connected and bridge.board)
    bridge.enable(True)
    bridge.assume_homed()
    _poll_until(bridge, lambda: bridge.board.get('homed') == '1')
    _r_where_homing_leaves_it(bridge, config)
    times = [i * 0.02 for i in range(200)]
    path = [[0.3 * math.sin(t), 0.0, 0.05, 0.0, 0.0, 0.0] for t in times]
    assert bridge.start_run(times, path)[0]
    _poll_until(bridge, lambda: bridge.board.get('state') == p.RUNNING)
    assert bridge.stop()[0]
    _poll_until(bridge, lambda: bridge.board.get('state') == p.IDLE)
    assert bridge.message == 'Stopped' and bridge.run is None


def test_bridge_goes_to_the_start_and_stops(config, board):
    bridge = ArmBridge(config, board, log=lambda m: None)
    _poll_until(bridge, lambda: bridge.connected and bridge.board)
    bridge.enable(True)
    bridge.assume_homed()
    _poll_until(bridge, lambda: bridge.board.get('homed') == '1')
    _r_where_homing_leaves_it(bridge, config)
    r = config.joint('R').homing.end
    times = [i * 0.02 for i in range(51)]
    # Far too fast to run (Theta 50 rad/s), but going to its start is fine.
    path = [[0.3 + 50 * t, 0.02, r, 0.1, -0.2, 1.0] for t in times]
    assert not bridge.start_run(times, path)[0]
    ok, message = bridge.go_to_start(times, path)
    assert ok, message
    assert bridge.go_to_start(times, path) == (False, 'Already moving')
    _poll_until(bridge, lambda: bridge.message == "At the path's start")
    assert bridge.run is None and bridge.board['state'] == p.IDLE
    assert bridge.positions == pytest.approx(path[0], abs=2e-3)

    outside = [[0.0, 99.0, r, 0.0, 0.0, 0.0]]   # Z far above its max
    ok, message = bridge.go_to_start([0.0], outside)
    assert not ok and 'outside its limits' in message


def test_bridge_jogs_one_joint(config, board):
    link = board
    bridge = ArmBridge(config, link, log=lambda m: None)
    _poll_until(bridge, lambda: bridge.connected and bridge.board)
    bridge.enable(True)
    bridge.assume_homed()
    _poll_until(bridge, lambda: bridge.board.get('homed') == '1')
    _r_where_homing_leaves_it(bridge, config)
    before = p.parse_positions(bridge.board['pos'])

    ok, message = bridge.move_joint(3, 0.5, relative=True, speed_scale=0.5)   # Yaw
    assert ok, message
    _poll_until(bridge, lambda: bridge.message == 'Yaw moved')
    after = p.parse_positions(bridge.board['pos'])
    assert bridge.positions[3] == pytest.approx(0.5, abs=1 / 509)
    assert [a for i, a in enumerate(after) if i != 3] == [b for i, b in enumerate(before) if i != 3]

    ok, message = bridge.move_joint(1, 0.6)   # Z above its 0.268 m limit
    assert not ok and 'outside its limits' in message
    assert not bridge.move_joint(0, 0.1, speed_scale=0)[0]


# ----- driver setup (DRIVERS before ENABLE) -----------------------------------

def test_ok_reply_keeps_bare_words_as_message():
    reply = p.parse_line('5 OK q=64 all drivers answered\n')
    assert (reply.seq, reply.ok, reply.free, reply.values) == ('5', True, 64, {})
    assert reply.message == 'all drivers answered'


class _DriverBoard(BoardSim):
    """The fake board plus DRIVERS, replying like the Octopus firmware: one DRIVER line per
    driver, then OK, or ERR NO_ANSWER if any driver is silent."""

    def __init__(self, answering, **kwargs):
        super().__init__(**kwargs)
        self.answering = answering
        self.commands = []

    def handle(self, line, now):
        parsed = p.parse_request(line)
        if parsed:
            self.commands.append(parsed[1])
        if not parsed or parsed[1] != 'DRIVERS':
            return super().handle(line, now)
        seq = parsed[0]
        silent = 'NO ANSWER (motor power off, wrong jumpers, or wrong slot?)'
        out = [f'DRIVER {name} slot=0 type=TMC5160 version=0x30 {"ok" if ok else silent}\n'
               for name, ok in self.answering.items()]
        if all(self.answering.values()):
            out.append(f'{seq} OK q={self._free()} all drivers answered\n')
        else:
            out.append(f'{seq} ERR NO_ANSWER q={self._free()} some drivers did not answer\n')
        return out


def test_bridge_sends_the_driver_table_and_reconnects(config, tmp_path):
    sim = BoardSim()
    link = _serve_sim(sim, tmp_path)
    logs = []
    bridge = ArmBridge(config, link, log=logs.append)
    _poll_until(bridge, lambda: bridge.connected and bridge.board)
    assert bridge.proto == 3 and bridge.board['configured'] == '1'
    assert bridge.caps['max_spin_rate'] == 20000 and bridge.caps['min_stall_ma'] == 50
    assert [row[0] for row in sim.drivers] == ['THETA', 'Z1', 'Z2', 'R', 'YAW', 'PITCH', 'FOCUS']
    assert sim.focus_run_current() == 1000
    bridge.disconnect()

    # A restarted bridge with the same table connects again without a reset.
    bridge = ArmBridge(config, link, log=logs.append)
    _poll_until(bridge, lambda: bridge.connected and bridge.board)
    bridge.disconnect()

    # A changed table is refused until the board is reset.
    changed = load_config(CONFIG)
    changed.joint('YAW').drivers = (replace(changed.joint('YAW').drivers[0], slot=0),)
    bridge = ArmBridge(changed, link, log=logs.append)
    bridge.poll()
    assert not bridge.connected and 'reset the board' in bridge.message


class _HelloSim(BoardSim):
    """A board whose HELLO reply is changed by `edit` (a function of the values dict)."""

    def __init__(self, edit):
        super().__init__()
        self._edit = edit

    def _cmd_hello(self, args, now, out):
        values = super()._cmd_hello(args, now, out)
        self._edit(values)
        return values


@pytest.mark.parametrize('edit, message', [
    (lambda v: v.update(proto=2), 'board speaks protocol 2'),   # the removed v2 sketch
    (lambda v: v.pop('min_stall_ma'), 'missing min_stall_ma'),
])
def test_bridge_refuses_a_board_it_cannot_talk_to(config, tmp_path, edit, message):
    sim = _HelloSim(edit)
    bridge = ArmBridge(config, _serve_sim(sim, tmp_path), log=lambda m: None)
    bridge.poll()
    assert not bridge.connected and message in bridge.message
    assert sim.drivers is None   # nothing was sent after HELLO


def _serve_sim(sim, tmp_path):
    link = str(tmp_path / 'octopus')
    threading.Thread(target=serve, args=(link, sim), daemon=True).start()
    _wait_for(link)
    return link


def test_bridge_configures_drivers_before_enable(config, tmp_path):
    sim = _DriverBoard({'THETA': True, 'Z1': True})
    bridge = ArmBridge(config, _serve_sim(sim, tmp_path), log=lambda m: None)
    _poll_until(bridge, lambda: bridge.connected and bridge.board)
    assert bridge.enable(True) == (True, 'OK')
    assert sim.commands.index('DRIVERS') == sim.commands.index('ENABLE') - 1
    assert bridge.connected and sim.enabled

    # Off then on again (as after motor power was cycled): configured again.
    assert bridge.enable(False)[0]
    assert bridge.enable(True)[0]
    assert sim.commands.count('DRIVERS') == 2


def test_bridge_reports_silent_drivers_but_still_enables(config, tmp_path):
    sim = _DriverBoard({'THETA': True, 'Z1': False, 'R': False})
    bridge = ArmBridge(config, _serve_sim(sim, tmp_path), log=lambda m: None)
    _poll_until(bridge, lambda: bridge.connected and bridge.board)
    assert bridge.enable(True)[0]
    assert sim.enabled
    assert 'Z1, R' in bridge.message and 'THETA' not in bridge.message


def test_bridge_enables_boards_without_drivers(config, board):
    """The fake board answers DRIVERS with BAD_CMD."""
    link = board
    bridge = ArmBridge(config, link, log=lambda m: None)
    _poll_until(bridge, lambda: bridge.connected and bridge.board)
    assert bridge.enable(True) == (True, 'OK')
    bridge.poll()
    assert bridge.board.get('enabled') == '1'


# ----- live jogging -------------------------------------------------------------

def _jogging_bridge(config, link):
    camera_path_ik = pytest.importorskip('camera_path_ik.arm_model')
    from arm_bridge.jog import JogGeometry, Jogger, jog_limits
    robot_description = pytest.importorskip('arm_description_v2').robot_description
    model = camera_path_ik.ArmModel.from_urdf(robot_description(arm_config_dir=CONFIG.parent))
    jogger = Jogger(JogGeometry.from_model(model), jog_limits(config, model), 0.02)
    bridge = ArmBridge(config, link, log=lambda m: None, jogger=jogger)
    _poll_until(bridge, lambda: bridge.connected and bridge.board)
    bridge.enable(True)
    bridge.assume_homed()
    _poll_until(bridge, lambda: bridge.board.get('homed') == '1')
    _r_where_homing_leaves_it(bridge, config)
    return bridge


def _poll_for(bridge, seconds, request=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if request is not None:
            bridge.set_jog_request(request)
        bridge.poll()
        time.sleep(0.02)


def test_bridge_jogs_live_and_stops_when_released(config, board):
    bridge = _jogging_bridge(config, board)
    bridge.set_jog_request([0, 0, 1, 0, 0, 0])
    _poll_for(bridge, 0.1)
    assert bridge.jog is None                     # Jog is off: requests are ignored
    assert bridge.set_jog_enabled(True)[0]
    assert bridge.start_run([0.0], [[0.0] * 6]) == (False, 'Turn Jog off first')

    _poll_for(bridge, 0.05, [0] * 6)              # sticks at rest after switching on
    _poll_for(bridge, 1.0, [0, 0, 1, 0, 0, 0])    # Z up
    assert bridge.jog is not None and bridge.board['state'] == p.RUNNING
    z = bridge.positions[1]
    assert z > config.joint('Z').home + 0.05      # 0.1 m/s after 0.33 s of ramp
    _poll_for(bridge, 1.0, [0, 0, 0, 0, 0, 0])    # let go: ramps down, END, DONE
    assert bridge.jog is None and bridge.board['state'] == p.IDLE
    assert bridge.jog_underruns == 0
    assert bridge.positions[1] - z < 0.03         # stopped within its braking distance

    assert bridge.set_jog_enabled(False)[0]
    assert bridge.start_run([0.0], [bridge.positions])[0]


def test_bridge_jog_stops_when_requests_stop_coming(config, board):
    bridge = _jogging_bridge(config, board)
    bridge.set_jog_enabled(True)
    _poll_for(bridge, 0.05, [0] * 6)
    _poll_for(bridge, 0.5, [1, 0, 0, 0, 0, 0])
    assert bridge.jog is not None
    _poll_for(bridge, 1.0)                        # no more requests: times out, ramps down
    assert bridge.jog is None and bridge.board['state'] == p.IDLE


def test_bridge_jog_waits_for_rest_after_a_stop(config, board):
    bridge = _jogging_bridge(config, board)
    bridge.set_jog_enabled(True)
    _poll_for(bridge, 0.05, [0] * 6)
    _poll_for(bridge, 0.3, [0, 1, 0, 0, 0, 0])
    assert bridge.jog is not None
    assert bridge.stop()[0]
    _poll_for(bridge, 0.4, [0, 1, 0, 0, 0, 0])    # stick still held after Esc
    assert bridge.jog is None
    _poll_for(bridge, 0.1, [0] * 6)
    _poll_for(bridge, 0.2, [0, 1, 0, 0, 0, 0])    # released and pushed again
    assert bridge.jog is not None


def test_bridge_jogs_a_joint_back_in_from_outside_its_limits(config, board):
    # Pitch past its max (a limit tightened in arm.yaml, say): the board's LIMITS would
    # refuse every segment, and snapping it in would be TOO_FAST. The bridge stretches
    # Pitch's LIMITS for the jog and puts them back after.
    bridge = _jogging_bridge(config, board)
    pitch = config.joint('PITCH')
    steps = p.parse_positions(bridge.board['pos'])
    steps[4] = pitch.to_steps(pitch.max + 0.2)
    assert bridge.link.check('SETPOS', *steps)
    bridge._read_status()
    bridge.set_jog_enabled(True)
    _poll_for(bridge, 0.05, [0] * 6)
    _poll_for(bridge, 1.5, [0, 0, 0, 0, -1, 0])   # tilt down, back toward the limits
    assert bridge.jog is not None and 'refused' not in bridge.message
    _poll_for(bridge, 1.0, [0] * 6)
    assert bridge.jog is None and bridge.board['state'] == p.IDLE
    assert bridge.positions[4] < pitch.max
    assert not bridge._limits_to_restore           # LIMITS put back after the jog


def test_bridge_jog_starts_locked_until_the_stick_is_at_rest(config, board):
    bridge = _jogging_bridge(config, board)
    bridge.set_jog_request([1, 0, 0, 0, 0, 0])
    bridge.set_jog_enabled(True)
    _poll_for(bridge, 0.3, [1, 0, 0, 0, 0, 0])    # held while Jog was switched on
    assert bridge.jog is None


# ----- fake board: stall homing (D-38) ------------------------------------------

def _homing_sim(**kw):
    sim = _ready_sim() if not kw else None
    if sim is None:
        sim = BoardSim(**kw)
        for line in ['HELLO', *_driver_table(), 'LIMITS THETA -8000 8000 4000',
                     'LIMITS Z -24000 36000 9000', 'LIMITS R 0 31200 9000',
                     'LIMITS YAW -2000 2000 2000', 'LIMITS PITCH -1000 1000 2000',
                     'LIMITS FOCUS 0 13000 9000', 'ENABLE']:
            assert ' OK ' in sim.handle(line, 0.0)[0], line
    return sim


def _run_sim(sim, t0, t1, step=0.01):
    out, t = [], t0
    while t < t1:
        t += step
        out += sim.update(t)
    return out


Z_CFG = 'HOMECFG Z 1 3200 8000 40000 36000 36000 400 0 1600'
Z_SG = 'HOMESG Z 0 1600 40 3 2 16 3 40'
R_CFG = 'HOMECFG R -1 3200 8000 40000 36000 0 400 2400 1600'
R_SG = 'HOMESG R 0 1100 40 3 2 16 3 40'
FOCUS_CFG = 'HOMECFG FOCUS -1 477 917 9167 5501 0 28 413 367'
FOCUS_SG = 'HOMESG FOCUS 30 180 40 2 2 8 3 28'


def _configured(sim, *lines):
    for line in lines:
        assert ' OK ' in sim.handle(line, 0)[0], line
    return sim


def _events(out, *names):
    events = [p.parse_line(line) for line in out]
    return [e for e in events if e.name in names] if names else events


def test_homecfg_and_homesg_are_checked():
    sim = _homing_sim(home_speedup=1)
    assert 'BAD_ARGS' in sim.handle('HOMECFG Z 0 3200 8000 40000 36000 36000 400 0 1600', 0)[0]
    assert 'BAD_ARGS' in sim.handle('HOMECFG Z 1 3200 8000 40000 36000 36000 400', 0)[0]
    assert 'BAD_ARGS' in sim.handle('HOMESG Z 70 1600 40 3 2 16 3 40', 0)[0]     # SGT -64..63
    assert 'BAD_ARGS' in sim.handle('HOMESG Z 0 2100 40 3 2 16 3 40', 0)[0]     # over run current
    assert 'BAD_ARGS' in sim.handle('HOMESG Z 0 1600 40 3 2 16 6 40', 0)[0]     # touches 0..5
    assert 'BAD_ARGS' in sim.handle('HOMESG FOCUS 300 180 40 2 2 8 3 28', 0)[0]  # SGTHRS 0..255
    _configured(sim, Z_CFG)
    assert 'HOMECFG and HOMESG' in sim.handle('HOME Z', 0)[0]
    _configured(sim, Z_SG, 'HOMECFG Z 1 3200 8000 40000 36000 36000 400 0 0')
    assert 'retouch' in sim.handle('HOME Z', 0)[0]
    sim.handle('HELLO', 0)   # forgotten with the limits
    assert 'NO_LIMITS' in sim.handle('HOME Z', 0)[0]


def test_home_r_touches_three_times_and_backs_off():
    sim = _configured(_homing_sim(home_speedup=1, seed=1), R_CFG, R_SG)
    assert ' OK ' in sim.handle('HOME R TRACE', 0)[0]
    assert p.parse_line(sim.handle('STATUS', 0)[0]).values['state'] == p.HOMING
    assert 'BAD_STATE' in sim.handle('SETPOS 0 0 0 0 0 0', 0)[0]
    out = _run_sim(sim, 0, 4.0)
    homed = _events(out, p.HOMED)[-1].values
    assert homed['joint'] == 'R' and homed['pos'] == '400'
    assert len(homed['touches'].split(',')) == 3 and int(homed['spread']) <= 40
    assert int(homed['base']) > 100
    touches = _events(out, p.TOUCH)
    assert [t.values['pass'] for t in touches] == ['0', '1', '2', '3']   # fast, then 3 slow
    sg = _events(out, p.SG)
    assert sg and {e.values['pass'] for e in sg} == {'0', '1', '2', '3'}
    status = p.parse_line(sim.handle('STATUS', 4.0)[0]).values
    assert status['state'] == p.IDLE and status['found'] == '0,0,1,0,0,0'
    assert status['homed'] == '0'   # the other joints still unknown
    assert 'NOT_HOMED' in sim.handle('1 SEG 20000 0 0 400 0 0 0', 4.0)[0]


def test_home_z_up_and_focus_by_uart():
    sim = _configured(_homing_sim(home_speedup=20, seed=2), Z_CFG, Z_SG, FOCUS_CFG, FOCUS_SG)
    sim.handle('HOME Z', 0)
    homed = _events(_run_sim(sim, 0, 3.0), p.HOMED)[-1].values
    assert homed['pos'] == '35600'
    assert _events(_run_sim(sim, 0, 0.1), p.HOMED) == []      # no trace, nothing more
    sim.handle('HOME FOCUS', 0)
    homed = _events(_run_sim(sim, 0, 3.0), p.HOMED)[-1].values
    assert homed['joint'] == 'FOCUS' and abs(int(homed['pos']) - 28) <= 28
    assert p.parse_line(sim.handle('STATUS', 0)[0]).values['found'] == '0,1,0,0,0,1'


def test_home_without_a_stall_faults():
    sim = _configured(_homing_sim(home_speedup=1),
                      'HOMECFG Z 1 3200 3200 40000 3200 36000 400 0 1600', Z_SG)  # never gets there
    sim.handle('HOME Z', 0)
    event = _events(_run_sim(sim, 0, 1.2))[-1]
    assert (event.name, event.values['code'], event.values['reason']) == (
        p.EVENT_FAULT, p.HOME_FAILED, 'no_stall')
    assert p.parse_line(sim.handle('STATUS', 1.2)[0]).values['state'] == p.FAULT


def test_home_with_a_low_baseline_faults():
    # sgt -14 puts the free-running reading near 20: the drop can't be seen.
    sim = _configured(_homing_sim(home_speedup=1), Z_CFG, 'HOMESG Z -14 1600 40 3 2 16 3 40')
    sim.handle('HOME Z', 0)
    event = _events(_run_sim(sim, 0, 2.0), p.EVENT_FAULT)[-1]
    assert event.values['reason'] == 'low_baseline'


def test_stop_while_homing():
    sim = _configured(_homing_sim(home_speedup=1), Z_CFG, Z_SG)
    sim.handle('HOME Z', 0)
    _run_sim(sim, 0, 0.5)
    out = sim.handle('STOP', 0.5)
    assert p.parse_line(out[-1]).name == p.STOPPED
    status = p.parse_line(sim.handle('STATUS', 0.5)[0]).values
    assert status['state'] == p.IDLE and status['found'] == '0,0,0,0,0,0'
    assert 3900 < p.parse_positions(status['pos'])[1] < 4100   # 0.5 s at 8000 steps/s


def test_setpos_keeps_a_found_joint_only_if_unchanged():
    sim = _configured(_homing_sim(home_speedup=20), R_CFG, R_SG)
    sim.handle('HOME R', 0)
    _run_sim(sim, 0, 1.0)
    sim.handle('SETPOS 0 0 400 0 0 0', 1.0)
    assert p.parse_line(sim.handle('STATUS', 1.0)[0]).values['found'] == '0,0,1,0,0,0'
    sim.handle('SETPOS 0 0 0 0 0 0', 1.0)
    assert p.parse_line(sim.handle('STATUS', 1.0)[0]).values['found'] == '0,0,0,0,0,0'


def test_sgscan_streams_readings_and_stops_at_the_stop():
    sim = _configured(_homing_sim(home_speedup=1, seed=3), R_CFG)   # R's stop is at 0
    assert ' OK ' in sim.handle('SGSCAN R 3200 3200 40000 1100 0 1', 0)[0]   # away: free
    out = _run_sim(sim, 0, 1.5)
    scanned = _events(out, p.SCANNED)[-1].values
    assert scanned['hard'] == '0' and scanned['moved'] == '3200'
    assert len(_events(out, p.SG)) > 150 and _events(out, p.SG)[0].values['base'] == '-1'
    sim.handle('SGSCAN R -6400 3200 40000 1100 0 1', 1.5)                 # back into it
    scanned = _events(_run_sim(sim, 1.5, 4.0), p.SCANNED)[-1].values
    assert scanned['hard'] == '1' and 3100 < int(scanned['moved']) < 3600


# ----- gate homing (D-40) ------------------------------------------------------------------

# Yaw's arm.yaml homing in steps: clockwise (-1) to the gate at step 0, flag_width 2116.
YAW_CFG = 'HOMECFG YAW -1 705 3527 28215 46555 0 141 2116 353'
YAW_GATE = 'HOMEGATE YAW 1 3 21'
YAW = p.JOINTS.index('YAW')


def _gate_sim(start, **kw):
    """A configured fake board with Yaw `start` steps from its gate (true = counted)."""
    sim = _configured(_homing_sim(**{'home_speedup': 20, **kw}), YAW_CFG, YAW_GATE)
    sim.pos[YAW] = float(start)
    return sim


def _home_yaw(sim, trace=False):
    assert ' OK ' in sim.handle('HOME YAW' + (' TRACE' if trace else ''), 0)[0]
    out = _run_sim(sim, 0, 10.0)
    assert sim.state != p.HOMING
    return out


def test_homegate_is_checked_and_switches_the_method():
    sim = _homing_sim(home_speedup=1)
    assert 'BAD_ARGS' in sim.handle('HOMEGATE YAW 2 3 21', 0)[0]     # blocked 0 or 1
    assert 'BAD_ARGS' in sim.handle('HOMEGATE YAW 1 6 21', 0)[0]     # touches 0..5
    assert 'BAD_ARGS' in sim.handle('HOMEGATE YAW 1 3', 0)[0]
    _configured(sim, YAW_CFG)
    assert 'HOMESG or HOMEGATE' in sim.handle('HOME YAW', 0)[0]
    _configured(sim, YAW_GATE)
    assert sim.home_gate and not sim.home_sg
    _configured(sim, 'HOMESG YAW 30 180 40 2 2 8 3 28')            # back to stall
    assert sim.home_sg and not sim.home_gate
    hello = p.parse_line(sim.handle('HELLO', 0)[0])
    assert hello.values['homing'] == 'stall,gate' and hello.values['fw'] == 'fake-0.11'
    assert not sim.home_gate and not sim.home_sg                    # forgotten at HELLO


@pytest.mark.parametrize('start', [3000, 0, -500])   # before the gate, at it, on the tab
def test_gate_homing_touches_three_times_and_ends_clear_of_the_gate(start):
    sim = _gate_sim(start)
    out = _home_yaw(sim, trace=True)
    homed = _events(out, p.HOMED)[-1].values
    assert homed['joint'] == 'YAW' and homed['pos'] == '141'          # gate_at + backoff
    assert homed['touches'] == '0,0,0' and homed['spread'] == '0'
    touches = _events(out, p.TOUCH)
    assert [t.values['pass'] for t in touches] == ['0', '1', '2', '3']
    assert {t.values['how'] for t in touches} == {'gate'} and not _events(out, p.SG)
    assert sim.true_off[YAW] == 0                                     # the count is the truth
    status = p.parse_line(sim.handle('STATUS', 10.0)[0]).values
    assert status['state'] == p.IDLE and status['found'] == '0,0,0,1,0,0'


@pytest.mark.parametrize('level', [1, 0])
def test_status_stops_reads_the_pretend_gate(level):
    # The tab blocks the gate from stop_pos (0) for flag_width in the homing direction (-1).
    def stops(at):
        sim.pos[YAW] = float(at)
        values = p.parse_line(sim.handle('STATUS', 0)[0]).values
        return [int(v) for v in values['stops'].split(',')]
    sim = _gate_sim(3000, gate_level=level)
    assert stops(3000) == [1, 1, 1, 1 - level, 1, 1]      # open: the others pulled up
    assert stops(-500)[YAW] == level                       # on the tab: blocked
    assert stops(-5000)[YAW] == 1 - level                  # past it


def test_wrong_gate_polarity_fails_as_gate_never_cleared():
    sim = _gate_sim(3000, gate_level=0)      # the gate reads 0 blocked; HOMEGATE says 1
    event = _events(_home_yaw(sim), p.EVENT_FAULT)[-1].values
    assert (event['code'], event['reason']) == (p.HOME_FAILED, 'gate_stuck')
    status = p.parse_line(sim.handle('STATUS', 10.0)[0]).values
    assert status['state'] == p.FAULT and status['found'] == '0,0,0,0,0,0'


@pytest.mark.parametrize('start', [0, -500])   # at the gate, on the tab
def test_wrong_gate_polarity_on_the_tab_fails_as_gate_wide(start):
    # Wrong polarity with the tab in the gate reads "clear", so the search trips where the
    # tab leaves it (its far edge). The check behind it then finds "blocked" within a tab's
    # width: far narrower than a real clear stretch.
    sim = _gate_sim(start, gate_level=0)
    event = _events(_home_yaw(sim), p.EVENT_FAULT)[-1].values
    assert (event['code'], event['reason']) == (p.HOME_FAILED, 'gate_wide')
    status = p.parse_line(sim.handle('STATUS', 10.0)[0]).values
    assert status['state'] == p.FAULT and status['found'] == '0,0,0,0,0,0'


def test_bridge_explains_a_gate_read_blocked_too_wide(config, tmp_path):
    sim = BoardSim(home_speedup=20, gate_level=0)
    bridge = ArmBridge(config, _serve_sim(sim, tmp_path), log=lambda m: None)
    _poll_until(bridge, lambda: bridge.connected and bridge.board)
    assert bridge.enable(True)[0]
    sim.pos[YAW] = -500.0                    # on the tab
    assert bridge.home('Yaw')[0]
    _poll_until(bridge, lambda: bridge.message.startswith('Homing Yaw failed'))
    assert 'blocked far wider than its tab: check gate_blocked_reads' in bridge.message


def test_gate_that_never_trips_faults():
    sim = _gate_sim(-3000)                   # past the gate: one tab, so never reached
    event = _events(_home_yaw(sim), p.EVENT_FAULT)[-1].values
    assert event['reason'] == 'no_gate' and event['searched'] == '46555'


def test_stop_while_gate_homing():
    sim = _gate_sim(40000, home_speedup=1)
    sim.handle('HOME YAW', 0)
    _run_sim(sim, 0, 0.5)
    assert p.parse_line(sim.handle('STOP', 0.5)[-1]).name == p.STOPPED
    status = p.parse_line(sim.handle('STATUS', 0.5)[0]).values
    assert status['state'] == p.IDLE and status['found'] == '0,0,0,0,0,0'


def test_bridge_explains_a_wrong_gate_polarity(config, tmp_path):
    sim = BoardSim(home_speedup=20, gate_level=0)
    bridge = ArmBridge(config, _serve_sim(sim, tmp_path), log=lambda m: None)
    _poll_until(bridge, lambda: bridge.connected and bridge.board)
    assert bridge.enable(True)[0]
    sim.pos[YAW] = 3000.0                    # off the tab
    assert bridge.home('Yaw')[0]
    _poll_until(bridge, lambda: bridge.message.startswith('Homing Yaw failed'))
    assert 'gate never cleared: check gate_blocked_reads' in bridge.message


def test_old_firmware_cannot_home_to_gates(config, tmp_path):
    logs = []
    sim = _HelloSim(lambda v: v.update(homing='stall'))
    bridge = ArmBridge(config, _serve_sim(sim, tmp_path), log=logs.append)
    _poll_until(bridge, lambda: bridge.connected and bridge.board)
    assert bridge.homeable == ['Z', 'R', 'PITCH', 'FOCUS']
    assert not sim.home_gate
    assert any('cannot home Yaw (gate homing' in m for m in logs)
    assert bridge.enable(True)[0]
    ok, message = bridge.home('Yaw')
    assert not ok and 'flash the current firmware' in message


# ----- the full homing cycle (arm.yaml home_sequence) ----------------------------------------

def test_home_all_runs_the_cycle_in_order(config, tmp_path):
    sim = BoardSim(home_speedup=20)
    bridge = ArmBridge(config, _serve_sim(sim, tmp_path), log=lambda m: None)
    _poll_until(bridge, lambda: bridge.connected and bridge.board)
    assert bridge.home_all() == (False, 'Turn the motors on first')
    assert bridge.enable(True)[0]
    assert bridge.home_all() == (True, 'OK')
    assert bridge.home_all() == (False, 'Already homing all')
    assert bridge.home('Z') == (False, 'Home all is running')
    assert bridge.move_joint(1, 0.05) == (False, 'Home all is running')

    r = config.joint('R')
    i_r = config.names.index('R')
    messages, r_seen = [], []

    def finished():
        if not messages or messages[-1] != bridge.message:
            messages.append(bridge.message)
        if bridge.positions is not None:
            r_seen.append(bridge.positions[i_r])
        return bridge.cycle is None
    _poll_until(bridge, finished, timeout=60.0)

    assert bridge.message.startswith('Home all done: homed R, Yaw, Z, Pitch.'), messages
    assert 'Not homed by the cycle: Theta, Focus' in bridge.message
    # In order: R homed, pulled in to 0 (past its 1 cm min), Yaw homed and turned 20 deg
    # counterclockwise, Z, Pitch, then R out to 1 cm last.
    steps = [m for m in messages if m.startswith('Home all ')]
    assert [m.split(': ', 1)[1] for m in steps[:-1]] == [
        'homing R…', 'moving R to 0 mm…', 'homing Yaw…', 'turning Yaw by 20 deg…',
        'homing Z…', 'homing Pitch…', 'moving R to 10 mm…']
    assert min(r_seen) == pytest.approx(0.0, abs=1e-5)       # pulled right in for Yaw
    pos = bridge.positions
    assert pos[i_r] == pytest.approx(r.min, abs=1e-5)       # back out to 1 cm, last
    yaw = config.joint('YAW')
    assert pos[config.names.index('YAW')] == pytest.approx(
        yaw.homing.end + math.radians(20), abs=3e-3)          # + = counterclockwise
    for name in ('Z', 'PITCH'):
        j = config.joint(name)
        assert pos[config.names.index(name)] == pytest.approx(j.homing.end, abs=3e-3), name
    assert bridge.board['homed'] == '1'
    assert bridge.board['found'] == '0,1,1,1,1,0'           # Theta and Focus: declared only
    # R's board limit is back to 1 cm: the stretch was for the cycle only.
    assert sim.limits[i_r][:2] == r.step_limits()


def test_home_all_stops_and_puts_the_limits_back(config, tmp_path):
    sim = BoardSim(home_speedup=20)
    bridge = ArmBridge(config, _serve_sim(sim, tmp_path), log=lambda m: None)
    _poll_until(bridge, lambda: bridge.connected and bridge.board)
    assert bridge.enable(True)[0]
    i_r = config.names.index('R')
    assert bridge.home_all()[0]
    # Stop it while R is being pulled in (its limit stretched to the stop).
    _poll_until(bridge, lambda: 'moving R to 0 mm' in bridge.message, timeout=30.0)
    assert sim.limits[i_r][0] == config.joint('R').to_steps(0.0)
    bridge.stop()
    _poll_until(bridge, lambda: bridge.cycle is None and bridge.board.get('state') == p.IDLE)
    assert bridge.message.startswith('Home all stopped at step 2 (move R to 0): Stopped')
    _poll_until(bridge, lambda: sim.limits[i_r][:2] == config.joint('R').step_limits())
