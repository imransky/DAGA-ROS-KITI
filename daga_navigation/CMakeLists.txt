cmake_minimum_required(VERSION 3.0.2)
project(daga_navigation)
find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  sensor_msgs
  mavros_msgs
)
catkin_package()
catkin_install_python(PROGRAMS
  scripts/daga_mission_manager.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
