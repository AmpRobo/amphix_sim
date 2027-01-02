cmake_minimum_required(VERSION 3.8)
project(amphix_control_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ActuatorCmd.msg"
  "msg/ActuatorStatus.msg"
  "msg/AuxCommand.msg"
  "msg/Configuration.msg"
  "msg/ControllerState.msg"
  "msg/Corrections.msg"
  "msg/DubinsPath.msg"
  "msg/Gains.msg"
  "msg/LQRTrajectory.msg"
  "msg/Odometry.msg"
  "msg/OutputData.msg"
  "msg/PPROutputData.msg"
  "msg/PathSample.msg"
  "msg/PolynomialTrajectory.msg"
  "msg/RobotCommand.msg"
  "msg/RobotStatus.msg"
  "msg/SO3Command.msg"
  "msg/Serial.msg"
  "msg/StatusData.msg"
  "msg/TRPYCommand.msg"
  "msg/UnitCmd.msg"
  "msg/UnitStatus.msg"
  "srv/PlanPath.srv"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs nav_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
