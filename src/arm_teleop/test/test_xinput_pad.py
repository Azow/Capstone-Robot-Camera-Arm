"""XInput readings -> joy_node's layout, so config/xbox.yaml reads them like joy_node's."""

import base64

import pytest

from arm_teleop.mapping import Mapping, Teleop
from arm_teleop.xinput_pad import parse_line, powershell_command, to_joy

A, B, LB, RB, START = 0x1000, 0x2000, 0x0100, 0x0200, 0x0010


def test_rest_is_centred_with_triggers_released():
    axes, buttons = to_joy(0, 0, 0, 0, 0, 0, 0)
    assert axes == [0.0, 0.0, 0.0, 0.0, 1.0, 1.0]
    assert buttons == [0] * 15


def test_axes_follow_the_sdl_signs():
    # left stick pushed left and up, right stick right and down, triggers full
    axes, _ = to_joy(0, 255, 255, -32768, 32767, 32767, -32768)
    assert axes == [1.0, 1.0, -1.0, -1.0, -1.0, -1.0]


def test_buttons_land_on_the_sdl_numbers():
    _, buttons = to_joy(A | B | LB | RB | START, 0, 0, 0, 0, 0, 0)
    assert [i for i, b in enumerate(buttons) if b] == [0, 1, 6, 9, 10]


def test_parse_line():
    assert parse_line('0 1234 8192 0 255 -5 7 0 0\n') == (0, 8192, 0, 255, -5, 7, 0, 0)
    assert parse_line('none\n') is None
    assert parse_line('0 1 2 x 4 5 6 7 8') is None


def test_powershell_command_carries_the_slot():
    cmd = powershell_command(slot=2)
    script = base64.b64decode(cmd[-1]).decode('utf-16-le')
    assert '$want = 2' in script and 'XInputGetState' in script


@pytest.fixture
def teleop():
    import os
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'xbox.yaml')
    return Teleop(Mapping.load(path))


def test_xbox_yaml_reads_xinput_like_joy_node(teleop):
    """Through arm_teleop: B unlocks at rest, then left stick up = +y, right = +x, RT = Z up,
    LB = focus far."""
    t = 0.0
    for b in (B, 0):                                      # press and release B at rest
        teleop.on_joy(*to_joy(b, 0, 0, 0, 0, 0, 0), t)
        t += 0.02
    out = teleop.on_joy(*to_joy(LB, 0, 255, 0, 32767, 0, 0), t)
    assert out[1] == pytest.approx(1.0)          # vy: left stick up
    assert out[0] == 0.0
    assert out[2] == pytest.approx(1.0)          # vz: RT
    assert out[5] == -1.0                        # focus toward infinity (LB)
    out = teleop.on_joy(*to_joy(0, 0, 0, 32767, 0, 0, 0), t + 0.02)
    assert out[0] == pytest.approx(1.0)          # vx: left stick right
