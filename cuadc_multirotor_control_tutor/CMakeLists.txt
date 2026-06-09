cmake_minimum_required(VERSION 3.0.2)
project(cuadc_multirotor_control_tutor)

find_package(catkin REQUIRED COMPONENTS
  rospy
  geometry_msgs
  cuadc_interfaces
)

catkin_python_setup()

catkin_package(
  CATKIN_DEPENDS rospy geometry_msgs cuadc_interfaces
)

catkin_install_python(PROGRAMS
  scripts/mission_node
  scripts/sim_drone_node
  scripts/fake_vision_node
  scripts/drop_control_node
  scripts/safety_monitor_node
  scripts/control_debug_node
  scripts/logger_node
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch docs pure_python_demo
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
