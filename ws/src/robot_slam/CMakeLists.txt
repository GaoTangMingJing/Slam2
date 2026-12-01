cmake_minimum_required(VERSION 3.8)
project(robot_slam)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/check_rgbd.py scripts/wait_camera_tf.py DESTINATION lib/${PROJECT_NAME})
ament_package()
