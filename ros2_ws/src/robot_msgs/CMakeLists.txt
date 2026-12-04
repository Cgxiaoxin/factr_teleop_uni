cmake_minimum_required(VERSION 3.8)
project(robot_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# rosidl also copies its Python helper from the build tree into site-packages.
set(CMAKE_BUILD_RPATH_USE_ORIGIN TRUE)

rosidl_generate_interfaces(${PROJECT_NAME}
  # Untimed planning data, separate from execution references.
  "msg/GeometricPoint.msg"
  "msg/GeometricPath.msg"
  "msg/ModeSchedule.msg"
  "msg/Primitive.msg"

  # A trajectory contains points; each point describes one instant.
  "msg/JointPoint.msg"
  "msg/CartesianPoint.msg"
  "msg/TrajectoryPoint.msg"
  "msg/Trajectory.msg"

  # High-rate joint streaming.
  "msg/JointCommand.msg"
  "msg/ControlModeState.msg"

  "srv/MoveJointGroups.srv"
  "srv/GetControlCfg.srv"
  "srv/SwitchControlMode.srv"

  "action/PlanningAction.action"
  "action/ControlAction.action"
  DEPENDENCIES
    action_msgs
    builtin_interfaces
    geometry_msgs
    std_msgs
)

install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY examples DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
