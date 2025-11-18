cmake_minimum_required(VERSION 3.0.2)
project(position_based_visual_servo)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  fiducial_msgs
  tf
  cv_bridge
  sensor_msgs
)

catkin_package()

# Install Python scripts
catkin_install_python(PROGRAMS
  PBVS_realsense_ros.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

# Install other Python modules
catkin_install_python(PROGRAMS
  PBVS.py
  PBVS_realsense.py
  aruco_axis.py
  GUI.py
  rotm2euler.py
  realsense_utils.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)