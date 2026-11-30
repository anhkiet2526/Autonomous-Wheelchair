cmake_minimum_required(VERSION 3.8)
project(wheelchair_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(wheelchair_system SHARED
  src/wheelchair_system.cpp
)

target_include_directories(wheelchair_system PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(wheelchair_system
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  pluginlib
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
)

pluginlib_export_plugin_description_file(
  hardware_interface
  wheelchair_hardware.xml
)

install(
  TARGETS wheelchair_system
  DESTINATION lib
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  FILES wheelchair_hardware.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
