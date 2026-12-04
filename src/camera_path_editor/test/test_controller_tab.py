from camera_path_interfaces.msg import ArmStatus

from camera_path_editor.controller_tab import checklist


def first_todo(steps):
    return next((text for text, done, _ in steps if not done), None)


def test_no_bridge_starts_at_board():
    assert first_todo(checklist(None, 'controller', True, True)) == 'Board connected'


def test_steps_in_order():
    s = ArmStatus(connected=True, state='IDLE')
    assert first_todo(checklist(s, 'controller', True, True)) == 'Motors on'
    s.enabled = True
    assert first_todo(checklist(s, 'controller', True, True)) == 'Homed'
    s.homed = True
    assert first_todo(checklist(s, 'controller', True, True)) == 'Jog on'
    s.jog_enabled = True
    assert first_todo(checklist(s, 'controller', False, True)) == 'Xbox controller connected'
    assert first_todo(checklist(s, 'keyboard', False, True)) == 'Keyboard pad'
    assert first_todo(checklist(s, 'keyboard', True, True)) == 'Unlocked'
    assert first_todo(checklist(s, 'keyboard', True, False)) is None
