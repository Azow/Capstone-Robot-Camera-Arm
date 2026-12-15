"""ROS node for arm_bridge: the link between ROS and the Octopus board.

Keeps the latest timed path from camera_path_ik (/camera_path/trajectory) and,
on /arm/run, streams it to the board (D-09). Publishes the board's position on
/joint_states (so RViz shows the real arm) and an ArmStatus on /arm/status for
the editor panel.

Services (std_srvs): /arm/run, /arm/go_to_start (move to the path's first point and stop),
/arm/stop, /arm/clear (Trigger), /arm/enable
(SetBool), and /arm/assume_homed (Trigger: tells the board the joints that have no homing
are sitting at the home position). /arm/home_joint (HomeJoint) homes one joint by its
arm.yaml homing (D-38). /arm/home_all (Trigger) runs the full homing cycle, arm.yaml's
home_sequence (R, R in to 0, Yaw, Yaw turned 20 deg, Z, Pitch, R out to min). /arm/move_joint (MoveJoint) moves one joint, for the manual
jogging window.

Live jogging (docs/controller_jog_plan.md): /arm/jog_enable (SetBool) switches it on (off at
startup); then JogCommands on /arm/jog (from arm_teleop) drive the arm. The arm geometry for
it comes from the URDF (urdf_path), like camera_path_ik's IK.

The serial port is handled on its own thread, so a slow or missing board never
blocks ROS callbacks.
"""

import queue
import threading
import time

import rclpy
from camera_path_interfaces.msg import ArmStatus, JogCommand
from camera_path_interfaces.srv import HomeJoint, MoveJoint
import camera_path_topics as topics
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory

from arm_bridge.bridge import JOG_SEGMENT_US, ArmBridge
from arm_bridge.jog import JogGeometry, Jogger, jog_limits
from arm_bridge.planner import PlanError, load_config, reorder

TRAJECTORY_TOPIC = topics.TRAJECTORY
JOINT_TOPIC = topics.JOINT_STATES
STATUS_TOPIC = topics.ARM_STATUS
JOG_TOPIC = topics.ARM_JOG

COMMAND_TIMEOUT = 2.0   # s a service waits for the serial thread
STATUS_EVERY = 5        # polls per ArmStatus (10 Hz at the default poll_period); the panel
                        # doesn't need more

LATCHED_QOS = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)


class BridgeNode(Node):

    def __init__(self):
        super().__init__('arm_bridge')
        self.declare_parameter('port', '/dev/octopus')
        self.declare_parameter('config', '')   # '' = arm_config's arm.yaml
        self.declare_parameter('poll_period', 0.02)
        self.declare_parameter('urdf_path', '')   # '' = arm_description_v2's rendered xacro
        self.declare_parameter('jog_lookahead', 0.06)
        self.declare_parameter('jog_timeout', 0.15)

        self._config = load_config(self.get_parameter('config').value or None)
        self._bridge = ArmBridge(self._config, self.get_parameter('port').value,
                                 log=self.get_logger().info,
                                 jogger=self._make_jogger(),
                                 jog_lookahead=self.get_parameter('jog_lookahead').value,
                                 jog_timeout=self.get_parameter('jog_timeout').value)
        self._period = self.get_parameter('poll_period').value
        self._trajectory = None
        self._commands = queue.Queue()   # jobs for the serial thread
        self._polls = 0

        self._joint_pub = self.create_publisher(JointState, JOINT_TOPIC, 10)
        self._status_pub = self.create_publisher(ArmStatus, STATUS_TOPIC, 10)
        self.create_subscription(JointTrajectory, TRAJECTORY_TOPIC, self._on_trajectory,
                                 LATCHED_QOS)
        b = self._bridge
        for name, function in (('run', self._run), ('go_to_start', self._go_to_start),
                               ('stop', b.stop), ('clear', b.clear),
                               ('assume_homed', b.assume_homed), ('home_all', b.home_all)):
            self.create_service(Trigger, topics.arm_trigger(name),
                                self._trigger_handler(function))
        self.create_service(SetBool, topics.ARM_ENABLE, self._on_enable)
        self.create_service(MoveJoint, topics.ARM_MOVE_JOINT, self._on_move_joint)
        self.create_service(HomeJoint, topics.ARM_HOME_JOINT, self._on_home_joint)
        self.create_service(SetBool, topics.ARM_JOG_ENABLE, self._on_jog_enable)
        self.create_subscription(JogCommand, JOG_TOPIC, self._on_jog, 10)

        self.get_logger().info(f'Joint config from {self._config.path}')
        self._running = True
        self._thread = threading.Thread(target=self._serial_loop, daemon=True)
        self._thread.start()

    def shutdown(self):
        self._running = False
        self._thread.join(timeout=1.0)
        if self._bridge.link:
            # Leave the board stopped, not playing a queue nobody is feeding.
            self._bridge.stop()
        if self._bridge.link:   # stop() drops the link if the board has gone
            self._bridge.link.close()

    def _make_jogger(self):
        """The live-jogging maths, from the URDF and the config; None (jogging unavailable,
        everything else still works) if either doesn't suit it."""
        path = self.get_parameter('urdf_path').value
        try:
            from camera_path_ik.arm_model import ArmModel   # numpy and the URDF parser
            from arm_description_v2 import load_urdf
            model = ArmModel.from_urdf(load_urdf(path))
            return Jogger(JogGeometry.from_model(model), jog_limits(self._config, model),
                          JOG_SEGMENT_US / 1e6)
        except Exception as e:   # OSError, ImportError, JogError, ValueError, xacro's
            self.get_logger().warning(f'Live jogging unavailable: {e}')
            return None

    # ----- ROS side ----------------------------------------------------------

    def _on_trajectory(self, msg):
        self._trajectory = msg

    def _call(self, function, *args):
        """Run function on the serial thread and wait for its (ok, message)."""
        done = threading.Event()
        result = [(False, 'arm_bridge is busy, try again')]

        def job():
            result[0] = function(*args)
            done.set()
        self._commands.put(job)
        done.wait(COMMAND_TIMEOUT)
        return result[0]

    def _trigger_handler(self, function):
        def handler(request, response):
            response.success, response.message = self._call(function)
            return response
        return handler

    def _on_jog(self, msg):
        self._bridge.set_jog_request((msg.vx, msg.vy, msg.vz, msg.yaw_rate, msg.pitch_rate,
                                      msg.focus_rate))

    def _on_jog_enable(self, request, response):
        response.success, response.message = self._call(self._bridge.set_jog_enabled,
                                                        request.data)
        return response

    def _on_enable(self, request, response):
        response.success, response.message = self._call(self._bridge.enable, request.data)
        return response

    def _on_move_joint(self, request, response):
        names = self._config.urdf_names
        if request.joint not in names:
            response.success = False
            response.message = f'Unknown joint {request.joint!r}; expected one of {names}'
            return response
        response.success, response.message = self._call(
            self._bridge.move_joint, names.index(request.joint), request.value,
            request.relative, request.speed_scale)
        return response

    def _on_home_joint(self, request, response):
        response.success, response.message = self._call(self._bridge.home, request.joint)
        return response

    def _path(self):
        """The latest trajectory as (times, positions in board order), or raise PlanError."""
        msg = self._trajectory
        if msg is None or not msg.points:
            raise PlanError('No path from camera_path_ik yet')
        positions = [reorder(self._config, msg.joint_names, list(pt.positions))
                     for pt in msg.points]
        times = [pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9 for pt in msg.points]
        return times, positions

    def _run(self):
        try:
            return self._bridge.start_run(*self._path())
        except PlanError as e:
            return False, str(e)

    def _go_to_start(self):
        try:
            return self._bridge.go_to_start(*self._path())
        except PlanError as e:
            return False, str(e)

    # ----- serial thread -----------------------------------------------------

    def _serial_loop(self):
        while self._running and rclpy.ok():
            started = time.monotonic()
            while not self._commands.empty():
                self._commands.get()()
            self._bridge.poll()
            self._publish()
            time.sleep(max(0.0, self._period - (time.monotonic() - started)))

    def _publish(self):
        b = self._bridge
        if b.connected and b.positions is not None:
            joints = JointState()
            joints.header.stamp = self.get_clock().now().to_msg()
            joints.name = self._config.urdf_names
            joints.position = [float(v) for v in b.positions]
            self._joint_pub.publish(joints)
        self._polls += 1
        if self._polls % STATUS_EVERY:
            return
        board = b.board
        status = ArmStatus(
            connected=b.connected,
            state=board.get('state', ''),
            homed=board.get('homed') == '1',
            enabled=board.get('enabled') == '1',
            running=b.run is not None,
            progress=float(b.progress),
            duration=float(b.run.duration if b.run else 0.0),
            message=b.message,
            jog_enabled=b.jog_enabled,
            jogging=b.jog is not None)
        if b.connected and 'pos' in board:
            joints = self._config.joints
            status.joint_names = self._config.urdf_names
            status.positions = [float(v) for v in b.positions]
            status.steps = [int(v) for v in board['pos'].split(',')]
            status.lower = [float(j.min) for j in joints]
            status.upper = [float(j.max) for j in joints]
            found = board.get('found', '').split(',')
            status.found = [f == '1' for f in found] if len(found) == len(joints) else []
            status.homeable = [self._config.joint(n).urdf_name for n in b.homeable]
        self._status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = BridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.shutdown()
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
