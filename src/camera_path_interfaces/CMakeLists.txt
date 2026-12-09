cmake_minimum_required(VERSION 3.8)
project(camera_path_interfaces)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PathRow.msg"
  "msg/PathTable.msg"
  "msg/PathIkStatus.msg"
  "msg/PlaybackState.msg"
  "msg/ArmStatus.msg"
  "msg/JogCommand.msg"
  "srv/MoveJoint.srv"
  "srv/HomeJoint.srv"
  DEPENDENCIES geometry_msgs builtin_interfaces
)

# Topic and service names, shared by every node (camera_path_topics/__init__.py).
ament_python_install_package(camera_path_topics)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
