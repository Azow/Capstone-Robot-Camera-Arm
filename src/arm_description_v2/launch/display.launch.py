import os

from ament_index_python.packages import get_package_share_directory
import arm_description_v2
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('arm_description_v2')
    # Rendered from camera_arm_v2.urdf.xacro, with limits from arm_config's arm.yaml.
    robot_description = arm_description_v2.robot_description()
    with open(os.path.join(pkg_share, 'urdf', 'scene.urdf')) as f:
        scene_description = f.read()

    return LaunchDescription([
        # robot_state_publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        # The pillar (scene.urdf), published separately from the arm
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='scene_state_publisher',
            namespace='scene',
            parameters=[{'robot_description': scene_description}],
        ),
        # Publish joint states (with sliders) so robot_state_publisher has something to work with
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(pkg_share, 'launch', 'display.rviz')],
        ),
    ])
