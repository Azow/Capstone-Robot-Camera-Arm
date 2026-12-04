"""Camera path: the editor, the arm model, IK, a camera view, RViz, and optionally an arm.

    ros2 launch camera_path_ik preview.launch.py

A start-up window asks which arm to use and which editor tab to open first
(camera_path_editor/startup_dialog.py; it remembers the last choices):

    Simulator only   RViz and the editor; nothing talks to a board.
    Simulated arm    arm_bridge + the Python fake board: Run on arm and the controller
                     work exactly as on the real arm.
    Real arm         arm_bridge + the Octopus board on a serial port.

With an arm, RViz shows the board's position as the solid arm and the IK preview as a
see-through ghost, and the controller nodes run too: arm_teleop and the Xbox reader
(xinput_pad on WSL, where the kernel has no Xbox driver; joy_node elsewhere). The
editor's Controller tab picks the input (Xbox or the keyboard pad drawn in the tab).

Giving arm:= on the command line skips the window, for scripts:

    ros2 launch camera_path_ik preview.launch.py arm:=fake tab:=controller
    ros2 launch camera_path_ik preview.launch.py arm:=serial port:=/dev/ttyACM0
"""

import json
import os
import subprocess
import sys

import arm_description_v2
from ament_index_python.packages import get_package_share_directory
import camera_path_topics as topics
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


FAKE_PORT = '/tmp/fake_octopus'
ARGS = ('arm', 'port', 'tab', 'sample_period', 'arrow_every', 'free_spin')


def _is_wsl():
    try:
        with open('/proc/version') as f:
            return 'microsoft' in f.read().lower()
    except OSError:
        return False


def _choices(context):
    """The settings: from the start-up window (arm:=ask), else from the launch arguments.
    None means the window was cancelled."""
    given = {name: LaunchConfiguration(name).perform(context) for name in ARGS}
    if given['arm'] == 'ask':
        result = subprocess.run([sys.executable, '-m', 'camera_path_editor.startup_dialog'],
                                stdout=subprocess.PIPE, text=True)
        if result.returncode != 0:
            return None
        return json.loads(result.stdout.strip().splitlines()[-1])
    return {
        'arm': given['arm'],
        'port': given['port'],
        'tab': given['tab'],
        'sample_period': float(given['sample_period']),
        'arrow_every': int(given['arrow_every']),
        'free_spin': given['free_spin'].lower() in ('true', '1', 'yes'),
    }


def _launch(context):
    c = _choices(context)
    if c is None:
        return [LogInfo(msg='Start-up window cancelled.'), Shutdown(reason='cancelled')]
    arm = c['arm']
    with_arm = arm != 'none'

    urdf_dir = os.path.join(get_package_share_directory('arm_description_v2'), 'urdf')
    rviz_dir = os.path.join(get_package_share_directory('camera_path_ik'), 'rviz')
    # The arm, rendered from its xacro with limits from arm_config. ik_node and arm_bridge
    # render the same thing themselves (urdf_path '' = this).
    robot_description = arm_description_v2.robot_description()
    with open(os.path.join(urdf_dir, 'scene.urdf')) as f:
        scene_description = f.read()

    actions = [
        LogInfo(msg=f'Arm: {arm}' + (f' ({c["port"]})' if arm == 'serial' else '')
                + f', opening the {c["tab"]} tab.'),
        # The editor: table panel and path drawing.
        Node(package='camera_path_editor', executable='path_node', name='camera_path_node',
             output='screen',
             parameters=[{'sample_period': c['sample_period'],
                          'arrow_every': c['arrow_every']}]),
        Node(package='camera_path_editor', executable='path_panel', name='camera_path_panel',
             output='screen', parameters=[{'arm': arm, 'tab': c['tab']}]),
        # The arm: robot_state_publisher turns /joint_states into TF.
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        # The pillar, on its own so the Camera View can hide the arm but still show it.
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='scene_state_publisher', namespace='scene',
             parameters=[{'robot_description': scene_description}]),
        # Blank image + camera info, so RViz can draw the scene from the camera.
        Node(package='arm_description_v2', executable='fake_camera'),
        Node(package='camera_path_ik', executable='ik_node', name='camera_path_ik',
             output='screen',
             parameters=[{'urdf_path': '', 'sample_period': c['sample_period'],
                          'free_spin': c['free_spin']}],
             # With an arm, /joint_states is the board's position; the preview moves the ghost.
             remappings=([(topics.JOINT_STATES, topics.PREVIEW_JOINT_STATES)]
                         if with_arm else [])),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', os.path.join(
                 rviz_dir, 'preview_arm.rviz' if with_arm else 'preview.rviz')]),
    ]
    if not with_arm:
        return actions

    if arm == 'fake':
        port = FAKE_PORT
        actions.append(ExecuteProcess(
            cmd=['ros2', 'run', 'arm_bridge', 'fake_board', '--link', FAKE_PORT],
            output='screen'))
    else:
        port = c['port']
    actions += [
        Node(package='arm_bridge', executable='arm_bridge', name='arm_bridge', output='screen',
             parameters=[{'port': port, 'urdf_path': ''}]),
        # The ghost: the IK preview on its own model, every frame prefixed "preview/".
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='preview_state_publisher', namespace='preview',
             parameters=[{'robot_description': robot_description,
                          'frame_prefix': 'preview/'}]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='preview_tf',
             arguments=['--frame-id', 'base_link', '--child-frame-id', 'preview/base_link']),
        # Live jogging: arm_teleop picks /joy (Xbox) or /joy/keyboard (the editor's
        # keyboard pad) as the editor's Controller tab says.
        Node(package='arm_teleop', executable='teleop', name='arm_teleop', output='screen'),
    ]
    if _is_wsl():
        actions.append(Node(package='arm_teleop', executable='xinput_pad', name='xinput_pad',
                            output='screen'))
    else:
        # autorepeat: keep publishing at 50 Hz while the sticks are held still, so
        # arm_teleop's timeout only fires when the controller is really gone.
        actions.append(Node(package='joy', executable='joy_node', name='joy_node',
                            parameters=[{'autorepeat_rate': 50.0, 'deadzone': 0.05}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'arm', default_value='ask', choices=['ask', 'none', 'fake', 'serial'],
            description='ask: show the start-up window. Otherwise skip it and use: none '
                        '(simulator only), fake (simulated arm) or serial (the real arm)'),
        DeclareLaunchArgument(
            'port', default_value='/dev/octopus',
            description='Serial port of the board, for arm:=serial'),
        DeclareLaunchArgument(
            'tab', default_value='planner', choices=['planner', 'controller'],
            description='Editor tab to open first (when arm:= is given)'),
        DeclareLaunchArgument(
            'sample_period', default_value='0.02',
            description='Seconds between dense path points (editor drawing and IK use the same)'),
        DeclareLaunchArgument(
            'arrow_every', default_value='5',
            description='Draw an aim arrow on every Nth dense point'),
        DeclareLaunchArgument(
            'free_spin', default_value='false',
            description='Ignore the Theta and Yaw limits so they can spin freely (testing aid)'),
        OpaqueFunction(function=_launch),
    ])
