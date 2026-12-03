cmake_minimum_required(VERSION 3.0.2)
project(agbot_rumoca_bridge)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS rumoca_ros_bridge.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
