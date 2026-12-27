cmake_minimum_required(VERSION 3.0.2)
project(lw_motion_pkg)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  mavros_msgs
  rospy
  nav_msgs
  tf
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs mavros_msgs rospy nav_msgs tf
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(PROGRAMS
  scripts/lw1_coba.py
  scripts/lw1_final.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
