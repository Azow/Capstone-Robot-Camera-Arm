"""Preview IK: the editor, the arm model, the IK node, a camera view, and RViz.

Type a path in the editor panel and the arm follows it in RViz. The Camera
panel shows the view from the arm's camera, so the focus point (red) should
stay in the middle of it.

arm:=fake or arm:=serial also runs arm_bridge, so the editor's Arm controls can
run the path on the Python fake board or on the real board (port:=..., default
/dev/octopus). RViz then shows the board's position as the solid arm and the
preview as a see-through ghost.

jog:=keyboard (with arm:=fake or arm:=serial) adds live jogging from the keyboard
pad window, which stands in for the Xbox controller; jog:=xinput reads the real
controller on Windows through XInput (WSL: its kernel has no Xbox driver); jog:=joy reads
it through joy_node (native Linux). Either way arm_teleop maps it to /arm/jog. Turn
Jog on in the editor's Arm row (after Motors on and Set home here), then press
B (Space on the keyboard pad) to unlock.
"""

import os

import arm_description_v2
from ament_index_python.packages import get_package_share_directory
import camera_path_topics as topics
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


FAKE_PORT = '/tmp/fake_octopus'


def _arm_dependent_nodes(context, urdf_path, robot_description, sample_period, free_spin):
    """ik_node and RViz, plus arm_bridge, a board and the ghost arm unless arm:=none."""
    arm = LaunchConfiguration('arm').perform(context)
    rviz_dir = os.path.join(get_package_share_directory('camera_path_ik'), 'rviz')
    ik_node = Node(
        package='camera_path_ik',
        executable='ik_node',
        name='camera_path_ik',
        output='screen',
        parameters=[{
            'urdf_path': urdf_path,
            'sample_period': sample_period,
            'free_spin': free_spin,
        }],
        # With an arm attached, /joint_states is the board's position; the preview
        # moves the ghost instead.
        remappings=[] if arm == 'none' else [(topics.JOINT_STATES, topics.PREVIEW_JOINT_STATES)],
    )
    rviz_config = os.path.join(rviz_dir, 'preview.rviz' if arm == 'none' else 'preview_arm.rviz')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
    )
    if arm == 'none':
        return [ik_node, rviz]

    actions = [ik_node, rviz]
    if arm == 'fake':
        port = FAKE_PORT
        actions.append(ExecuteProcess(
            cmd=['ros2', 'run', 'arm_bridge', 'fake_board', '--link', FAKE_PORT],
            output='screen'))
    else:
        port = LaunchConfiguration('port').perform(context)
    actions += [
        Node(
            package='arm_bridge',
            executable='arm_bridge',
            name='arm_bridge',
            output='screen',
            parameters=[{'port': port, 'urdf_path': urdf_path}],
        ),
        # The ghost: the IK preview on its own model, with every frame prefixed
        # "preview/" and attached to base_link.
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='preview_state_publisher',
            namespace='preview',
            parameters=[{'robot_description': robot_description,
                         'frame_prefix': 'preview/'}],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='preview_tf',
            arguments=['--frame-id', 'base_link', '--child-frame-id', 'preview/base_link'],
        ),
    ]
    actions += _jog_nodes(context)
    return actions


def _jog_nodes(context):
    """arm_teleop, fed by the keyboard pad, the XInput pad or joy_node
    (jog:=keyboard / xinput / joy)."""
    jog = LaunchConfiguration('jog').perform(context)
    if jog == 'none':
        return []
    nodes = [Node(package='arm_teleop', executable='teleop', name='arm_teleop',
                  output='screen')]
    if jog == 'keyboard':
        nodes.append(Node(package='arm_teleop', executable='keyboard_pad', name='keyboard_pad',
                          output='screen'))
    elif jog == 'xinput':
        nodes.append(Node(package='arm_teleop', executable='xinput_pad', name='xinput_pad',
                          output='screen'))
    else:
        # autorepeat: keep publishing at 50 Hz while the sticks are held still, so
        # arm_teleop's 0.15 s timeout only fires when the controller is really gone.
        nodes.append(Node(package='joy', executable='joy_node', name='joy_node',
                          parameters=[{'autorepeat_rate': 50.0, 'deadzone': 0.05}]))
    return nodes


def generate_launch_description():
    urdf_dir = os.path.join(get_package_share_directory('arm_description_v2'), 'urdf')
    # The arm, rendered from its xacro with limits from arm_config. ik_node and arm_bridge
    # render the same thing themselves (urdf_path '' = this), so pass nothing to them.
    robot_description = arm_description_v2.robot_description()
    urdf_path = ''
    with open(os.path.join(urdf_dir, 'scene.urdf')) as f:
        scene_description = f.read()

    sample_period = ParameterValue(LaunchConfiguration('sample_period'), value_type=float)
    arrow_every = ParameterValue(LaunchConfiguration('arrow_every'), value_type=int)
    free_spin = ParameterValue(LaunchConfiguration('free_spin'), value_type=bool)

    return LaunchDescription([
        DeclareLaunchArgument(
            'sample_period', default_value='0.02',
            description='Seconds between dense path points (editor drawing and IK use the same)'),
        DeclareLaunchArgument(
            'arrow_every', default_value='5',
            description='Draw an aim arrow on every Nth dense point'),
        # Off: the arm keeps every URDF joint limit. free_spin:=true is a testing aid.
        DeclareLaunchArgument(
            'free_spin', default_value='false',
            description='Ignore the Theta and Yaw limits so they can spin freely'),
        DeclareLaunchArgument(
            'arm', default_value='none', choices=['none', 'fake', 'serial'],
            description='Run paths on: none (preview only), fake (Python fake board), '
                        'or serial (the real board)'),
        DeclareLaunchArgument(
            'jog', default_value='none', choices=['none', 'keyboard', 'xinput', 'joy'],
            description='Live jogging (needs arm:=fake or serial): keyboard (the keyboard '
                        'pad window), xinput (the Xbox controller, read on Windows: use '
                        'this in WSL) or joy (the Xbox controller through joy_node)'),
        DeclareLaunchArgument(
            'port', default_value='/dev/octopus',
            description='Serial port of the board, for arm:=serial'),

        # The editor: table panel and path drawing.
        Node(
            package='camera_path_editor',
            executable='path_node',
            name='camera_path_node',
            output='screen',
            parameters=[{'sample_period': sample_period,
                         'arrow_every': arrow_every}],
        ),
        Node(
            package='camera_path_editor',
            executable='path_panel',
            name='camera_path_panel',
            output='screen',
        ),

        # The arm: robot_state_publisher turns /joint_states into TF.
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        # The pillar, on its own so the Camera View can hide the arm but still show it.
        # Its description goes to /scene/robot_description; TF still goes to /tf_static.
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='scene_state_publisher',
            namespace='scene',
            parameters=[{'robot_description': scene_description}],
        ),
        # Blank image + camera info, so RViz can draw the scene from the camera.
        Node(package='arm_description_v2', executable='fake_camera'),

        # IK, RViz, and (unless arm:=none) the bridge, a board and the ghost arm.
        OpaqueFunction(function=_arm_dependent_nodes,
                       args=[urdf_path, robot_description, sample_period, free_spin]),
    ])
