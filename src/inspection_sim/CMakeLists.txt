cmake_minimum_required(VERSION 3.8)
project(inspection_sim)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch models worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/odom_logger.py
  DESTINATION lib/${PROJECT_NAME}
)

# Lets Gazebo resolve model://seabed_flat and model://pipeline_straight
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

ament_package()
