cmake_minimum_required(VERSION 3.8)
project(underwater_sim)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch models worlds
  DESTINATION share/${PROJECT_NAME}
)

# Lets Gazebo resolve model://mbari_tethys after sourcing install/setup.bash
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

ament_package()
