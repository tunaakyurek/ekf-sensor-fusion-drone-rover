cmake_minimum_required(VERSION 3.0.2)
project(px4_gazebo_sim)

find_package(catkin REQUIRED)
catkin_python_setup()
catkin_package()

catkin_install_python(PROGRAMS
  scripts/eskf_node.py
  scripts/flight_recorder.py
  scripts/offboard_mission.py
  scripts/use_external_estimate.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config launch worlds DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
