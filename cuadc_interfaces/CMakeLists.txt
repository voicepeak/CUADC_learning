cmake_minimum_required(VERSION 3.0.2)
project(cuadc_interfaces)

find_package(catkin REQUIRED COMPONENTS
  message_generation
  std_msgs
)

add_message_files(
  FILES
  DroneState.msg
  MissionState.msg
  DropTarget.msg
  ReconTarget.msg
  DropCommand.msg
  DropStatus.msg
  SafetyStatus.msg
)

add_service_files(
  FILES
  StartMission.srv
  AbortMission.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS message_runtime std_msgs
)
