"""Keyboard pad: stands in for the Xbox controller, for testing jogging without one.

Publishes sensor_msgs/Joy on /joy/keyboard at 50 Hz, laid out like the real pad: the keys are
physical stick directions in joy_node's SDL layout (W = left stick up), and trigger and button
numbers come from the same mapping file arm_teleop reads, so what a key does follows that file
exactly as the real stick does. Everything
downstream (arm_teleop's lock and trigger handling, arm_bridge's jog) runs exactly as it would
with the controller. Keys work while the pad has focus; clicking elsewhere releases everything.

PadWidget is the pad; the editor's Controller tab embeds it. `ros2 run arm_teleop keyboard_pad`
shows it in a window of its own (KeyboardPad), which also selects the keyboard input.

    W / S        left stick up / down      wrist +y / -y   (with config/xbox.yaml)
    A / D        left stick left / right   wrist -x / +x
    R / F        RT / LT                   Z up / down
    Arrows       right stick               pan (left/right), tilt (up/down)
    Q / E        LB / RB                   focus toward infinity / close
    Space        B                         lock / unlock
    Shift        (held)                    sticks and triggers at half deflection
"""

import signal
import sys
import time

import rclpy
from camera_path_interfaces.msg import ArmStatus
import camera_path_topics as topics
from python_qt_binding.QtCore import QPointF, QRectF, Qt, QTimer
from python_qt_binding.QtGui import QColor, QFont, QPainter, QPen
from python_qt_binding.QtWidgets import QApplication, QLabel, QVBoxLayout, QWidget
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String

from arm_teleop.mapping import Mapping, unrescale
from arm_teleop.teleop_node import LOCKED_TOPIC, default_mapping

RATE = 50.0          # Hz, like joy_node with autorepeat_rate 50
STALE = 1.0          # s without a message before a status is shown as unknown
FINE = 0.5           # deflection with Shift held
LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)

# key -> (control, direction)
KEYS = {
    Qt.Key_W: ('left_v', 1), Qt.Key_S: ('left_v', -1),
    Qt.Key_A: ('left_h', 1), Qt.Key_D: ('left_h', -1),
    Qt.Key_Left: ('right_h', 1), Qt.Key_Right: ('right_h', -1),
    Qt.Key_Up: ('right_v', 1), Qt.Key_Down: ('right_v', -1),
    Qt.Key_R: ('z_up', 1), Qt.Key_F: ('z_down', 1),
    Qt.Key_Q: ('focus_far', 1), Qt.Key_E: ('focus_near', 1),
    Qt.Key_Space: ('lock', 1),
}

# Stick directions -> joy_node's SDL axes (+1 at left / up), like the real pad.
STICK_AXES = {'left_h': 0, 'left_v': 1, 'right_h': 2, 'right_v': 3}

HELP = ('<b>W A S D</b> move &nbsp; <b>R / F</b> Z up/down &nbsp; '
        '<b>arrows</b> pan/tilt<br><b>Q / E</b> focus far/near &nbsp; '
        '<b>Space</b> = B (lock/unlock) &nbsp; <b>Shift</b> half speed')


class PadView(QWidget):
    """Draws the pad: two sticks, two triggers, the shoulder buttons and B."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.state = {}
        self.setMinimumSize(420, 190)
        self.setFocusPolicy(Qt.NoFocus)

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        s = self.state
        w = self.width()
        fg = self.palette().windowText().color()
        on = QColor(40, 140, 220)

        def stick(cx, cy, horizontal, vertical, label):
            r = 42
            p.setPen(QPen(fg, 1.5))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(QPointF(cx, cy), r, r)
            p.setBrush(on)
            p.setPen(Qt.NoPen)
            # Stick left = +horizontal, up = +vertical.
            p.drawEllipse(QPointF(cx - horizontal * r * 0.8, cy - vertical * r * 0.8), 9, 9)
            p.setPen(fg)
            p.drawText(QRectF(cx - 60, cy + r + 4, 120, 18), Qt.AlignCenter, label)

        def bar(x, y, value, label):
            p.setPen(QPen(fg, 1.2))
            p.setBrush(Qt.NoBrush)
            p.drawRect(QRectF(x, y, 26, 70))
            p.setPen(Qt.NoPen)
            p.setBrush(on)
            p.drawRect(QRectF(x, y + 70 * (1 - value), 26, 70 * value))
            p.setPen(fg)
            p.drawText(QRectF(x - 20, y - 20, 66, 18), Qt.AlignCenter, label)

        def button(x, y, down, label, color=on):
            p.setPen(QPen(fg, 1.2))
            p.setBrush(color if down else Qt.NoBrush)
            p.drawRoundedRect(QRectF(x, y, 56, 22), 6, 6)
            p.setPen(fg)
            p.drawText(QRectF(x, y, 56, 22), Qt.AlignCenter, label)

        bar(20, 40, s.get('z_down', 0), 'LT (F)')
        bar(w - 46, 40, s.get('z_up', 0), 'RT (R)')
        button(64, 8, s.get('focus_far'), 'LB (Q)')
        button(w - 120, 8, s.get('focus_near'), 'RB (E)')
        stick(w * 0.3, 100, s.get('left_h', 0), s.get('left_v', 0), 'move (WASD)')
        stick(w * 0.7, 100, s.get('right_h', 0), s.get('right_v', 0), 'pan / tilt (arrows)')
        button(w / 2 - 28, 150, s.get('lock'), 'B (Space)', QColor(200, 50, 50))
        p.end()


class PadWidget(QWidget):
    """The keyboard pad itself: the drawing, the key help, and the keys. Publishes Joy on
    /joy/keyboard at 50 Hz while active (and while it isn't, nothing). Keys work while it has
    focus; losing focus releases everything. The editor's Controller tab embeds this."""

    def __init__(self, node, mapping, parent=None):
        super().__init__(parent)
        self._node = node
        self._m = mapping
        self._pub = node.create_publisher(Joy, topics.JOY_KEYBOARD, 10)
        self._held = {}            # control -> set of directions held
        self._fine = False
        self.setFocusPolicy(Qt.StrongFocus)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self._view = PadView()
        self._focus_label = QLabel()
        self._focus_label.setAlignment(Qt.AlignCenter)
        help_label = QLabel(HELP)
        help_label.setAlignment(Qt.AlignCenter)
        for widget in (self._view, self._focus_label, help_label):
            layout.addWidget(widget)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._show_focus()

    def set_active(self, active):
        """Start or stop publishing (and drop any held keys)."""
        if active and not self._timer.isActive():
            self._timer.start(round(1000 / RATE))
        elif not active:
            self._timer.stop()
            self._held.clear()
            self._view.state = {}
            self._view.update()

    # ----- keys --------------------------------------------------------------

    def keyPressEvent(self, event):
        self._fine = bool(event.modifiers() & Qt.ShiftModifier)
        control = KEYS.get(event.key())
        if control and not event.isAutoRepeat():
            self._held.setdefault(control[0], set()).add(control[1])
        elif not control:
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        self._fine = bool(event.modifiers() & Qt.ShiftModifier)
        control = KEYS.get(event.key())
        if control and not event.isAutoRepeat():
            self._held.get(control[0], set()).discard(control[1])
        elif not control:
            super().keyReleaseEvent(event)

    def focusInEvent(self, event):
        self._show_focus()
        super().focusInEvent(event)

    def focusOutEvent(self, event):
        self._held.clear()        # never leave a key "held" when focus goes elsewhere
        self._show_focus()
        super().focusOutEvent(event)

    def mousePressEvent(self, event):
        self.setFocus()
        super().mousePressEvent(event)

    def _show_focus(self):
        if self.hasFocus():
            self._focus_label.setText('Keys go to the pad.')
            self._focus_label.setStyleSheet('color: #228b22')
        else:
            self._focus_label.setText('Click the pad to use the keys.')
            self._focus_label.setStyleSheet('color: #c87800; font-weight: bold')

    def _value(self, control):
        held = self._held.get(control, ())
        v = float(sum(held))
        return v * (FINE if self._fine else 1.0)

    # ----- publishing ----------------------------------------------------------

    def _controls(self):
        c = {name: self._value(name) for name in (*STICK_AXES, 'z_up', 'z_down')}
        for name in ('focus_far', 'focus_near', 'lock'):
            c[name] = bool(self._held.get(name))
        return c

    def _joy(self, c):
        m = self._m
        size = 1 + max([m.z_down, m.z_up] + list(STICK_AXES.values()))
        axes = [0.0] * size
        for name, axis in STICK_AXES.items():
            axes[axis] = unrescale(c[name], m.deadzone)   # arm_teleop reads back c[name]
        for name, axis in (('z_down', m.z_down), ('z_up', m.z_up)):
            pressed = unrescale(c[name], m.trigger_deadzone)
            axes[axis] = m.trigger_rest + (m.trigger_full - m.trigger_rest) * pressed
        buttons = [0] * (1 + max(m.lock, m.focus_far, m.focus_near))
        buttons[m.lock] = int(c['lock'])
        buttons[m.focus_far] = int(c['focus_far'])
        buttons[m.focus_near] = int(c['focus_near'])
        msg = Joy()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.axes = axes
        msg.buttons = buttons
        return msg

    def _tick(self):
        c = self._controls()
        self._pub.publish(self._joy(c))
        self._view.state = c
        self._view.update()


def arm_steps(status):
    """What still has to happen before the controller can move the arm, from an ArmStatus
    (None: arm_bridge not heard from). Returns (text, done)."""
    s = status
    if s is None:
        return 'arm_bridge not heard from', False
    if not s.connected:
        return 'arm_bridge: not connected to the board', False
    steps = []
    if not s.enabled:
        steps.append('Motors on')
    if not s.homed:
        steps.append('Home')
    if not s.jog_enabled:
        steps.append('Jog on (open the Controller tab)')
    state = 'jogging' if s.jogging else ('Jog on' if s.jog_enabled else 'Jog off')
    text = f'Arm: {s.state}, {state}.'
    if steps:
        text += ' In the editor: ' + ', then '.join(steps) + '.'
    if s.message:
        text += f'  ({s.message})'
    return text, not steps


class KeyboardPad(QWidget):
    """The stand-alone window (ros2 run arm_teleop keyboard_pad): the pad plus the lock and arm
    status. It also tells arm_teleop to use the keyboard input."""

    def __init__(self, node, mapping):
        super().__init__()
        self._node = node
        node.create_subscription(Bool, LOCKED_TOPIC, self._on_locked, LATCHED_QOS)
        node.create_subscription(ArmStatus, topics.ARM_STATUS, self._on_status, 1)
        self._input_pub = node.create_publisher(String, topics.TELEOP_INPUT, LATCHED_QOS)
        self._input_pub.publish(String(data='keyboard'))
        self._locked = None
        self._status = None
        self._status_heard = 0.0

        self.setWindowTitle('Keyboard pad')
        layout = QVBoxLayout(self)
        self._lock_label = QLabel()
        font = QFont()
        font.setPointSize(13)
        font.setBold(True)
        self._lock_label.setFont(font)
        self._lock_label.setAlignment(Qt.AlignCenter)
        self._arm_label = QLabel()
        self._arm_label.setAlignment(Qt.AlignCenter)
        self._arm_label.setWordWrap(True)
        self._pad = PadWidget(node, mapping)
        self.setFocusProxy(self._pad)
        for widget in (self._lock_label, self._arm_label, self._pad):
            layout.addWidget(widget)
        self._pad.set_active(True)
        self._show_status()

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._timer.start(round(1000 / RATE))

    def _tick(self):
        if not rclpy.ok():           # ROS shut down (launch stopping): close the window
            QApplication.quit()
            return
        rclpy.spin_once(self._node, timeout_sec=0)
        self._show_status()

    def _on_locked(self, msg):
        self._locked = msg.data

    def _on_status(self, msg):
        self._status = msg
        self._status_heard = time.monotonic()

    def _show_status(self):
        if self._locked is None:
            text, color = 'arm_teleop not running', 'gray'
        elif self._locked:
            text, color = 'LOCKED: press Space (B) to unlock', '#c83232'
        else:
            text, color = 'UNLOCKED: driving', '#228b22'
        self._lock_label.setText(text)
        self._lock_label.setStyleSheet(f'color: {color}')
        fresh = self._status is not None and time.monotonic() - self._status_heard <= STALE
        self._arm_label.setText(arm_steps(self._status if fresh else None)[0])


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('keyboard_pad')
    node.declare_parameter('mapping', default_mapping())
    mapping = Mapping.load(node.get_parameter('mapping').value)
    app = QApplication(sys.argv)
    pad = KeyboardPad(node, mapping)
    pad.show()
    pad.activateWindow()
    pad.setFocus()
    # Let Ctrl+C / launch shutdown close the window (as the editor panel does).
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    exit_code = app.exec_()
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
