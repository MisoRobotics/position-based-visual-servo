cmake_minimum_required(VERSION 3.0.2)
project(position_based_visual_servo)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  sensor_msgs
  cv_bridge
  tf
)

catkin_package()

# Make Python scripts executable
catkin_install_python(PROGRAMS
  pbvs_pose_publisher.py
  basket_spawner.py
  pose_subscriber_example.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)