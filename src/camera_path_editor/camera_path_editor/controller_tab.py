"""The editor's Controller tab: live jogging with the Xbox controller or the keyboard pad.

The panel turns jogging on while this tab is open and off when you leave it (path_panel.py);
this tab shows everything else needed to drive:

- the input: the Xbox controller (/joy, from xinput_pad or joy_node) or the keyboard pad drawn
  right here (/joy/keyboard). The choice goes to arm_teleop on /arm_teleop/input, and is
  remembered. Switching locks the pad.
- a readiness checklist, from the arm's status, the input and arm_teleop's lock, with the first
  thing still to do in bold;
- a live readout of the jog command arm_teleop sends (/arm/jog).
"""

import time

from camera_path_interfaces.msg import JogCommand
import camera_path_topics as topics
from python_qt_binding.QtCore import QRectF, QSettings, Qt, QTimer
from python_qt_binding.QtGui import QColor, QFont, QPainter, QPen
from python_qt_binding.QtWidgets import (
    QButtonGroup, QFrame, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QRadioButton,
    QVBoxLayout, QWidget,
)
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String

LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
CONNECTED_WITHIN = 0.5     # s: the Xbox controller counts as connected if /joy was this recent
JOG_STALE = 0.3            # s: an older /arm/jog is shown as zeros
OK_COLOR = '#228b22'
BAD_COLOR = '#c83232'
TODO_COLOR = '#c87800'

# (JogCommand field, label, what + means)
READOUT = (
    ('vx', 'Move X', 'wrist +x'),
    ('vy', 'Move Y', 'wrist +y'),
    ('vz', 'Z', 'up'),
    ('yaw_rate', 'Pan', 'left'),
    ('pitch_rate', 'Tilt', 'up'),
    ('focus_rate', 'Focus', 'close'),
)


class _Bar(QWidget):
    """A -1..1 value as a bar growing left or right from the middle."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.value = 0.0
        self.setMinimumSize(160, 14)

    def paintEvent(self, _event):
        p = QPainter(self)
        r = QRectF(0.5, 0.5, self.width() - 1, self.height() - 1)
        fg = self.palette().windowText().color()
        p.setPen(QPen(fg, 1))
        p.drawRect(r)
        mid = r.center().x()
        p.drawLine(int(mid), int(r.top()), int(mid), int(r.bottom()))
        v = max(-1.0, min(1.0, self.value))
        if v:
            p.fillRect(QRectF(mid, r.top() + 2, v * (r.width() / 2 - 2), r.height() - 4),
                       QColor(40, 140, 220))
        p.end()


def checklist(status, input_name, input_connected, locked):
    """The readiness steps as [(text, done, hint)], in the order they have to happen."""
    s = status
    connected = s is not None and s.connected
    steps = [
        ('Board connected', connected,
         'arm_bridge is not running' if s is None else 'arm_bridge can\'t reach the board'),
        ('Motors on', connected and s.enabled, 'press Motors on in the Arm bar'),
        ('Homed', connected and s.homed,
         'press Home in the Arm bar (or Arm ▾ → Set home here on the bench)'),
        ('Jog on', connected and s.jog_enabled,
         'switches on by itself while this tab is open'
         + (' (wait for the arm to stop)' if connected and s.running else '')),
    ]
    if input_name == 'keyboard':
        steps.append(('Keyboard pad', input_connected, 'click the pad below so it gets the keys'))
    else:
        steps.append(('Xbox controller connected', input_connected,
                      'plug it in or turn it on (Windows sees it through XInput)'))
    steps.append(('Unlocked', locked is False,
                  'arm_teleop is not running' if locked is None
                  else ('press Space (B on the pad)' if input_name == 'keyboard'
                        else 'press B on the controller')))
    return steps


class ControllerTab(QWidget):

    def __init__(self, node, with_arm, parent=None):
        super().__init__(parent)
        self._node = node
        self._with_arm = with_arm
        self._status = None            # latest ArmStatus, or None (set by the panel)
        self._locked = None
        self._joy_heard = 0.0
        self._jog = None
        self._jog_heard = 0.0
        self._active = False
        self._settings = QSettings('camera_path', 'editor')
        self._input = self._settings.value('controller/input', 'controller')
        if self._input not in ('controller', 'keyboard'):
            self._input = 'controller'

        layout = QVBoxLayout(self)
        if not with_arm:
            note = QLabel('<h3>No arm connected</h3>'
                          '<p>This session is <b>Simulator only</b>. To drive with the controller, '
                          'restart and choose <b>Simulated arm</b> or <b>Real arm</b> in the '
                          'start-up window.</p>')
            note.setWordWrap(True)
            note.setAlignment(Qt.AlignCenter)
            layout.addStretch()
            layout.addWidget(note)
            layout.addStretch()
            self._pad = None
            return

        self._input_pub = node.create_publisher(String, topics.TELEOP_INPUT, LATCHED_QOS)
        node.create_subscription(Bool, topics.TELEOP_LOCKED, self._on_locked, LATCHED_QOS)
        node.create_subscription(Joy, topics.JOY, self._on_joy, 1)
        node.create_subscription(JogCommand, topics.ARM_JOG, self._on_jog, 1)

        # Input choice.
        input_box = QGroupBox('Input')
        input_row = QHBoxLayout(input_box)
        self._input_group = QButtonGroup(self)
        self._xbox_radio = QRadioButton('Xbox controller')
        self._keyboard_radio = QRadioButton('Simulated (keyboard)')
        self._xbox_state = QLabel()
        for radio in (self._xbox_radio, self._keyboard_radio):
            self._input_group.addButton(radio)
        input_row.addWidget(self._xbox_radio)
        input_row.addWidget(self._xbox_state)
        input_row.addSpacing(24)
        input_row.addWidget(self._keyboard_radio)
        input_row.addStretch()
        (self._keyboard_radio if self._input == 'keyboard' else self._xbox_radio).setChecked(True)
        self._input_group.buttonClicked.connect(self._on_input_clicked)

        # Lock state, big.
        self._lock_label = QLabel()
        font = QFont()
        font.setPointSize(14)
        font.setBold(True)
        self._lock_label.setFont(font)
        self._lock_label.setAlignment(Qt.AlignCenter)

        # Checklist and live readout side by side.
        checks_box = QGroupBox('Ready to drive?')
        self._checks_layout = QVBoxLayout(checks_box)
        self._check_labels = []
        for _ in range(6):
            label = QLabel()
            label.setTextFormat(Qt.RichText)
            self._check_labels.append(label)
            self._checks_layout.addWidget(label)
        self._checks_layout.addStretch()

        readout_box = QGroupBox('Jog command (arm_teleop → arm)')
        grid = QGridLayout(readout_box)
        self._bars = {}
        for row, (field, label, plus) in enumerate(READOUT):
            grid.addWidget(QLabel(label), row, 0)
            bar = _Bar()
            grid.addWidget(bar, row, 1)
            grid.addWidget(QLabel(f'<span style="color: gray">+ = {plus}</span>'), row, 2)
            self._bars[field] = bar
        grid.setColumnStretch(1, 1)

        middle = QHBoxLayout()
        middle.addWidget(checks_box, 1)
        middle.addWidget(readout_box, 1)

        # The keyboard pad (arm_teleop's widget), shown for the Simulated input.
        self._pad = _make_pad(node)
        self._pad_frame = QFrame()
        self._pad_frame.setFrameShape(QFrame.StyledPanel)
        pad_layout = QVBoxLayout(self._pad_frame)
        pad_layout.addWidget(self._pad if self._pad is not None else QLabel(
            'The keyboard pad needs the arm_teleop package.'))

        layout.addWidget(input_box)
        layout.addWidget(self._lock_label)
        layout.addLayout(middle)
        layout.addWidget(self._pad_frame, 1)

        self._publish_input()
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.refresh)
        self._timer.start(100)
        self._apply_input()

    # ----- the panel's side ----------------------------------------------------

    def set_status(self, status):
        self._status = status

    def set_active(self, active):
        """The tab was opened (True) or left (False)."""
        self._active = active
        self._apply_input()

    # ----- input -------------------------------------------------------------

    def _on_input_clicked(self, _button):
        self._input = 'keyboard' if self._keyboard_radio.isChecked() else 'controller'
        self._settings.setValue('controller/input', self._input)
        self._publish_input()
        self._apply_input()

    def _publish_input(self):
        self._input_pub.publish(String(data=self._input))

    def _apply_input(self):
        if not self._with_arm:
            return
        keyboard = self._input == 'keyboard'
        self._pad_frame.setVisible(keyboard)
        if self._pad is not None:
            self._pad.set_active(keyboard and self._active)
            if keyboard and self._active:
                self._pad.setFocus()
        self.refresh()

    # ----- ROS ---------------------------------------------------------------

    def _on_locked(self, msg):
        self._locked = msg.data

    def _on_joy(self, _msg):
        self._joy_heard = time.monotonic()

    def _on_jog(self, msg):
        self._jog = msg
        self._jog_heard = time.monotonic()

    # ----- display -----------------------------------------------------------

    def refresh(self):
        if not self._with_arm:
            return
        now = time.monotonic()
        xbox = now - self._joy_heard <= CONNECTED_WITHIN
        self._xbox_state.setText(
            f'<span style="color: {OK_COLOR}">● connected</span>' if xbox
            else '<span style="color: gray">○ not connected</span>')
        if self._input == 'keyboard':
            input_ok = self._pad is not None and self._pad.hasFocus()
        else:
            input_ok = xbox

        steps = checklist(self._status, self._input, input_ok, self._locked)
        first_todo = next((i for i, (_, done, _) in enumerate(steps) if not done), None)
        for i, label in enumerate(self._check_labels):
            if i >= len(steps):
                label.setText('')
                continue
            text, done, hint = steps[i]
            if done:
                label.setText(f'<span style="color: {OK_COLOR}">✓</span> {text}')
            elif i == first_todo:
                label.setText(f'<span style="color: {TODO_COLOR}">➜</span> <b>{text}</b>'
                              f'<br>&nbsp;&nbsp;&nbsp;&nbsp;<i>{hint}</i>')
            else:
                label.setText(f'<span style="color: gray">○ {text}</span>')

        if first_todo is None:
            text, color = 'UNLOCKED: driving', OK_COLOR
        elif self._locked is False:
            text, color = f'Unlocked, but not ready: {steps[first_todo][0].lower()}', TODO_COLOR
        else:
            key = 'Space' if self._input == 'keyboard' else 'B'
            text, color = f'LOCKED: press {key} to unlock', BAD_COLOR
            if self._locked is None:
                text, color = 'arm_teleop is not running', 'gray'
        self._lock_label.setText(text)
        self._lock_label.setStyleSheet(f'color: {color}')

        jog = self._jog if self._jog is not None and now - self._jog_heard <= JOG_STALE else None
        for field, bar in self._bars.items():
            bar.value = getattr(jog, field) if jog is not None else 0.0
            bar.update()


def _make_pad(node):
    """arm_teleop's keyboard pad widget, or None if arm_teleop isn't installed."""
    try:
        from arm_teleop.keyboard_pad import PadWidget
        from arm_teleop.mapping import Mapping
        from arm_teleop.teleop_node import default_mapping
    except ImportError:
        return None
    return PadWidget(node, Mapping.load(default_mapping()))
