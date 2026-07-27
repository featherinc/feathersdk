cmake_minimum_required(VERSION 3.8)
project(feather_ros2_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SetMotorPosition.srv"
  "srv/SetMotorVelocity.srv"
  "srv/SetMotorCurrent.srv"
  "srv/SetMotorTorqueLimit.srv"
  "srv/SetMotorRunMode.srv"
  "srv/EnableMotor.srv"
  "srv/DisableMotor.srv"
  "srv/ZeroMotor.srv"
  "srv/MotorOperationCommand.srv"
  "srv/TriggerSafeStop.srv"
  "srv/SetArmPosition.srv"
  "srv/GetArmPosition.srv"
  "srv/NeckGoTo.srv"
  "srv/NeckSetSpeed.srv"
  "srv/TorsoGoTo.srv"
  "srv/GetTorsoHeight.srv"
  "srv/NavigationOrientAndMove.srv"
  "srv/NavigationRotateInPlace.srv"
  "srv/NavigationSetSpeed.srv"
  "srv/GetClientManifest.srv"
  "action/RecalibrateSystem.action"
  DEPENDENCIES std_msgs builtin_interfaces
)

ament_package()
