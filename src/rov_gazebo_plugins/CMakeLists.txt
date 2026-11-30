cmake_minimum_required(VERSION 3.8)
project(rov_gazebo_plugins)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_library(rov_thruster_plugin SHARED
  src/rov_thruster_plugin.cpp
)
target_include_directories(rov_thruster_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(rov_thruster_plugin
  gazebo_dev
  gazebo_ros
  rclcpp
  std_msgs
)

add_library(rov_hydrodynamics_plugin SHARED
  src/rov_hydrodynamics_plugin.cpp
)
target_include_directories(rov_hydrodynamics_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(rov_hydrodynamics_plugin
  gazebo_dev
)

install(
  TARGETS rov_thruster_plugin rov_hydrodynamics_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  DIRECTORY include/
  DESTINATION include
)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

ament_package()
