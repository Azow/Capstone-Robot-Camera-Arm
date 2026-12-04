"""arm_teleop: a game controller (/joy) -> live jog requests (/arm/jog) for arm_bridge.

The mapping (axis/button numbers, signs, deadzone) is a YAML file (config/xbox.yaml); the
logic is in mapping.py. Publishes /arm/jog at `rate` Hz, all zeros while locked, and the
lock state on /arm_teleop/locked (latched) for the keyboard pad and anything else that
wants to show it. Locks whenever arm_bridge reports Jog being switched on.

Two inputs: the Xbox pad on /joy and the keyboard pad on /joy/keyboard. Only the one named on
/arm_teleop/input (latched String, 'controller' or 'keyboard'; the editor's Controller tab sets
it) is used; the `input` parameter is the choice until that topic says otherwise. Switching
inputs locks, so the new one starts locked.
"""

import os
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from camera_path_interfaces.msg import ArmStatus, JogCommand
import camera_path_topics as topics
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String

from arm_teleop.mapping import Mapping, Teleop

LOCKED_TOPIC = topics.TELEOP_LOCKED
INPUT_TOPIC = topics.TELEOP_INPUT
INPUTS = {'controller': topics.JOY, 'keyboard': topics.JOY_KEYBOARD}
LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)


def default_mapping():
    return os.path.join(get_package_share_directory('arm_teleop'), 'config', 'xbox.yaml')


class TeleopNode(Node):

    def __init__(self):
        super().__init__('arm_teleop')
        self.declare_parameter('mapping', default_mapping())
        self.declare_parameter('rate', 50.0)
        self.declare_parameter('input', 'controller')
        path = self.get_parameter('mapping').value
        self._mapping = Mapping.load(path)
        self._teleop = Teleop(self._mapping)
        self._input = self._valid_input(self.get_parameter('input').value)
        self._jog_pub = self.create_publisher(JogCommand, topics.ARM_JOG, 10)
        self._locked_pub = self.create_publisher(Bool, LOCKED_TOPIC, LATCHED_QOS)
        for name, topic in INPUTS.items():
            self.create_subscription(Joy, topic, lambda msg, name=name: self._on_joy(name, msg),
                                     10)
        self.create_subscription(String, INPUT_TOPIC, self._on_input, LATCHED_QOS)
        self.create_subscription(ArmStatus, topics.ARM_STATUS, self._on_status, 1)
        self._jog_enabled = False
        self._shown_locked = None
        self.create_timer(1.0 / self.get_parameter('rate').value, self._tick)
        self.get_logger().info(f'Controller mapping from {path}. Input: {self._input}. '
                               'Locked: press B to unlock.')

    def _valid_input(self, name):
        if name in INPUTS:
            return name
        self.get_logger().warning(f'Unknown input {name!r}; using the controller')
        return 'controller'

    def _on_input(self, msg):
        name = self._valid_input(msg.data)
        if name != self._input:
            self._input = name
            self._teleop = Teleop(self._mapping)     # fresh state: locked, triggers unseen
            self.get_logger().info(f'Input: {name} ({INPUTS[name]}). Locked: press B to unlock.')

    def _on_joy(self, name, msg):
        if name == self._input:
            self._teleop.on_joy(list(msg.axes), list(msg.buttons), time.monotonic())

    def _on_status(self, msg):
        if msg.jog_enabled and not self._jog_enabled:
            self._teleop.lock()      # Jog just switched on: start locked
        self._jog_enabled = msg.jog_enabled

    def _tick(self):
        request = self._teleop.output(time.monotonic())
        msg = JogCommand()
        msg.stamp = self.get_clock().now().to_msg()
        msg.vx, msg.vy, msg.vz, msg.yaw_rate, msg.pitch_rate, msg.focus_rate = request
        self._jog_pub.publish(msg)
        locked = self._teleop.locked
        if locked != self._shown_locked:
            self._shown_locked = locked
            self._locked_pub.publish(Bool(data=locked))
            self.get_logger().info('Locked (press B to unlock)' if locked else 'Unlocked')


def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
