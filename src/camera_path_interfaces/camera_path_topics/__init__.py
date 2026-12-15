"""Every ROS topic and service name the camera path and arm nodes share, defined once.

    from camera_path_topics import TABLE, ARM_STATUS, arm_trigger

Installed by camera_path_interfaces (ament_cmake_python), under its own name so it doesn't
clash with the generated camera_path_interfaces message module.
"""

# ----- the path (camera_path_editor -> camera_path_ik) ---------------------------------------
TABLE = '/camera_path/table'                  # PathTable, latched: the edited path
MARKERS = '/camera_path/markers'              # MarkerArray: path_node's drawing of it
IK_STATUS = '/camera_path/ik_status'          # PathIkStatus: reachability per point
TRAJECTORY = '/camera_path/trajectory'        # JointTrajectory, latched: for arm_bridge
FOCUS_LABEL = '/camera_path/focus_label'      # Marker: focus distance label in RViz

# ----- playback (camera_path_ik) ------------------------------------------------------------
PLAYBACK = '/camera_path/playback'            # PlaybackState
SEEK = '/camera_path/seek'                    # UInt32: jump to a point
SET_PLAYING = '/camera_path/set_playing'      # SetBool service

# ----- joint states -------------------------------------------------------------------------
JOINT_STATES = '/joint_states'
PREVIEW_JOINT_STATES = '/preview/joint_states'   # the IK ghost when an arm is attached

# ----- the arm (arm_bridge) -----------------------------------------------------------------
ARM_STATUS = '/arm/status'                    # ArmStatus
ARM_JOG = '/arm/jog'                          # JogCommand (from arm_teleop)
ARM_ENABLE = '/arm/enable'                    # SetBool service: motors on/off
ARM_JOG_ENABLE = '/arm/jog_enable'            # SetBool service: live jogging on/off
ARM_MOVE_JOINT = '/arm/move_joint'            # MoveJoint service
ARM_HOME_JOINT = '/arm/home_joint'            # HomeJoint service: home one joint (D-38)
ARM_TRIGGERS = ('run', 'go_to_start', 'stop', 'clear', 'assume_homed',   # Trigger services
                'home_all')                    # home_all: arm.yaml's home_sequence


def arm_trigger(name):
    """The /arm/<name> Trigger service, for a name in ARM_TRIGGERS."""
    if name not in ARM_TRIGGERS:
        raise ValueError(f'{name!r} is not one of {ARM_TRIGGERS}')
    return f'/arm/{name}'


ARM_STOP = arm_trigger('stop')

# ----- controller (arm_teleop) --------------------------------------------------------------
JOY = '/joy'                                  # sensor_msgs/Joy, the Xbox pad (joy_node / xinput_pad)
JOY_KEYBOARD = '/joy/keyboard'                # sensor_msgs/Joy, the keyboard pad
TELEOP_LOCKED = '/arm_teleop/locked'          # Bool, latched: jogging locked out
TELEOP_INPUT = '/arm_teleop/input'            # String, latched: 'controller' or 'keyboard'

# ----- node parameter services (they follow the node names) -------------------------------
PATH_NODE_PARAMS = '/camera_path_node/set_parameters'
IK_NODE_PARAMS = '/camera_path_ik/set_parameters'
