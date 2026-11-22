"""arm_teleop: a game controller (/joy) -> live jog requests (/arm/jog) for arm_bridge.

The mapping (axis/button numbers, signs, deadzone) is a YAML file (config/xbox.yaml); the
logic is in mapping.py. Publishes /arm/jog at `rate` Hz, all zeros while locked, and the
lock state on /arm_teleop/locked (latched) for the keyboard pad and anything else that
wants to show it. Locks whenever arm_bridge reports Jog being switched on.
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
from std_msgs.msg import Bool

from arm_teleop.mapping import Mapping, Teleop

LOCKED_TOPIC = topics.TELEOP_LOCKED
LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)


def default_mapping():
    return os.path.join(get_package_share_directory('arm_teleop'), 'config', 'xbox.yaml')


class TeleopNode(Node):

    def __init__(self):
        super().__init__('arm_teleop')
        self.declare_parameter('mapping', default_mapping())
        self.declare_parameter('rate', 50.0)
        path = self.get_parameter('mapping').value
        self._teleop = Teleop(Mapping.load(path))
        self._jog_pub = self.create_publisher(JogCommand, topics.ARM_JOG, 10)
        self._locked_pub = self.create_publisher(Bool, LOCKED_TOPIC, LATCHED_QOS)
        self.create_subscription(Joy, topics.JOY, self._on_joy, 10)
        self.create_subscription(ArmStatus, topics.ARM_STATUS, self._on_status, 1)
        self._jog_enabled = False
        self._shown_locked = None
        self.create_timer(1.0 / self.get_parameter('rate').value, self._tick)
        self.get_logger().info(f'Controller mapping from {path}. Locked: press B to unlock.')

    def _on_joy(self, msg):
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
