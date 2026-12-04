"""arm_teleop's mapping and B lock (no ROS)."""

from pathlib import Path

import pytest

from arm_teleop.mapping import ZERO, Mapping, Teleop

DZ = Mapping.load(Path(__file__).resolve().parent.parent / 'config' / 'xbox.yaml')


def scaled(v, dz):
    return (abs(v) - dz) / (1 - dz) * (1 if v > 0 else -1)

XBOX = Path(__file__).resolve().parent.parent / 'config' / 'xbox.yaml'
REST_AXES = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0]    # sticks centred, triggers released
NO_BUTTONS = [0] * 15
B, LB, RB = 1, 9, 10


@pytest.fixture
def teleop():
    return Teleop(Mapping.load(XBOX))


def axes(**set_to):
    a = list(REST_AXES)
    for index, value in set_to.items():
        a[int(index[1:])] = value
    return a


def buttons(*down):
    b = list(NO_BUTTONS)
    for i in down:
        b[i] = 1
    return b


def unlock(teleop, t=0.0):
    teleop.on_joy(REST_AXES, buttons(B), t)
    teleop.on_joy(REST_AXES, NO_BUTTONS, t + 0.02)
    assert not teleop.locked


def test_starts_locked_and_outputs_zeros(teleop):
    assert teleop.locked
    assert teleop.on_joy(axes(a1=1.0), NO_BUTTONS, 0.0) == ZERO


def test_mapping_when_unlocked(teleop):
    unlock(teleop)
    # left stick up (+y) and half left (-x), RT fully, right stick left and down, RB
    out = teleop.on_joy(axes(a1=1.0, a0=0.5, a5=-1.0, a2=1.0, a3=-0.5), buttons(RB), 0.1)
    half = scaled(0.5, DZ.deadzone)
    assert out == pytest.approx((-half, 1.0, 1.0, 1.0, -half, 1.0))
    out = teleop.on_joy(axes(a4=0.0), buttons(LB), 0.12)       # LT half, LB
    assert out == pytest.approx((0, 0, -scaled(0.5, DZ.trigger_deadzone), 0, 0, -1.0))


def test_deadzone(teleop):
    unlock(teleop)
    assert teleop.on_joy(axes(a1=0.03, a2=-0.04), NO_BUTTONS, 0.1) == ZERO
    # this pad's right-stick drift: stays still, and B still unlocks
    assert teleop.on_joy(axes(a2=-0.168, a1=-0.025), NO_BUTTONS, 0.12) == ZERO
    drift = axes(a2=-0.168)
    teleop.on_joy(drift, buttons(B), 0.14)                 # lock
    teleop.on_joy(drift, NO_BUTTONS, 0.16)
    assert teleop.locked
    teleop.on_joy(drift, buttons(B), 0.18)                 # unlock
    teleop.on_joy(drift, NO_BUTTONS, 0.20)
    assert not teleop.locked


def test_deadzone_has_no_jump(teleop):
    unlock(teleop)
    just_out = teleop.on_joy(axes(a1=DZ.deadzone + 0.01), NO_BUTTONS, 0.1)[1]
    assert 0 < just_out < 0.02
    assert teleop.on_joy(axes(a1=-1.0), NO_BUTTONS, 0.12)[1] == pytest.approx(-1.0)


def test_b_locks_at_once_and_unlocks_only_at_rest(teleop):
    unlock(teleop)
    assert teleop.on_joy(axes(a1=1.0), NO_BUTTONS, 0.1)[1] == 1.0
    assert teleop.on_joy(axes(a1=1.0), buttons(B), 0.12) == ZERO     # lock
    assert teleop.locked
    teleop.on_joy(axes(a1=1.0), NO_BUTTONS, 0.14)
    teleop.on_joy(axes(a1=1.0), buttons(B), 0.16)                    # B again, stick held
    assert teleop.locked and teleop.unlock_pending
    assert teleop.on_joy(axes(a1=1.0), NO_BUTTONS, 0.18) == ZERO
    teleop.on_joy(REST_AXES, NO_BUTTONS, 0.2)                        # stick released
    assert not teleop.locked
    assert teleop.on_joy(axes(a1=1.0), NO_BUTTONS, 0.22)[1] == 1.0


def test_holding_b_does_not_toggle_repeatedly(teleop):
    unlock(teleop)
    for k in range(5):
        teleop.on_joy(REST_AXES, buttons(B), 0.1 + 0.02 * k)
    assert teleop.locked and not teleop.unlock_pending


def test_locks_when_the_controller_goes_quiet(teleop):
    unlock(teleop)
    assert teleop.output(0.1) == ZERO and not teleop.locked     # all at rest, still unlocked
    teleop.on_joy(axes(a1=1.0), NO_BUTTONS, 0.1)
    assert teleop.output(0.2)[1] == 1.0
    assert teleop.output(0.3) == ZERO and teleop.locked          # 0.2 s of nothing
    assert teleop.on_joy(axes(a1=1.0), NO_BUTTONS, 0.32) == ZERO  # back, but still locked


def test_trigger_ignored_until_seen_at_rest(teleop):
    # joy's quirk: a trigger reads 0 (half pressed) until first pressed.
    quirk = axes(a4=0.0, a5=0.0)
    teleop.on_joy(quirk, buttons(B), 0.0)
    teleop.on_joy(quirk, NO_BUTTONS, 0.02)
    assert not teleop.locked
    assert teleop.on_joy(quirk, NO_BUTTONS, 0.04) == ZERO        # Z doesn't move by itself
    teleop.on_joy(axes(a4=0.0), NO_BUTTONS, 0.06)                 # RT released: now trusted
    assert teleop.on_joy(axes(a4=0.0, a5=0.0), NO_BUTTONS, 0.08)[2] == pytest.approx(
        scaled(0.5, DZ.trigger_deadzone))


def test_fresh_teleop_ignores_triggers_never_seen_at_rest():
    t = Teleop(Mapping.load(XBOX))
    t.on_joy([0.0] * 6, buttons(B), 0.0)      # triggers read 0: not rest, not trusted
    t.on_joy([0.0] * 6, NO_BUTTONS, 0.02)
    assert not t.locked                       # untrusted triggers count as at rest
    assert t.output(0.02) == ZERO


def test_keyboard_pad_layout_reads_back_through_the_mapping():
    """The keyboard pad builds /joy from the same mapping; arm_teleop must read it back."""
    pytest.importorskip('python_qt_binding')
    pytest.importorskip('rclpy')
    from arm_teleop.keyboard_pad import PadWidget
    m = Mapping.load(XBOX)
    # Left stick fully right (+x) and half down (-y), right stick half left, fully down.
    controls = {'left_h': -1.0, 'left_v': -0.5, 'right_h': 0.5, 'right_v': -1.0,
                'z_up': 1.0, 'z_down': 0.0, 'focus_far': False, 'focus_near': True,
                'lock': False}

    class Clock:
        def now(self):
            class T:
                def to_msg(self):
                    from builtin_interfaces.msg import Time
                    return Time()
            return T()

    class FakePad:
        _m = m
        _node = type('N', (), {'get_clock': lambda self: Clock()})()
    msg = PadWidget._joy(FakePad(), controls)
    t = Teleop(m)
    rest = PadWidget._joy(FakePad(), dict(controls, left_h=0, left_v=0, right_h=0, right_v=0,
                                            z_up=0,
                                            focus_near=False))
    t.on_joy(list(rest.axes), list(rest.buttons), 0.0)
    t.on_joy(list(rest.axes), [1 if i == m.lock else 0 for i in range(len(rest.buttons))], 0.01)
    t.on_joy(list(rest.axes), list(rest.buttons), 0.02)
    assert t.on_joy(list(msg.axes), list(msg.buttons), 0.03) == pytest.approx(
        (1.0, -0.5, 1.0, 0.5, -1.0, 1.0))
