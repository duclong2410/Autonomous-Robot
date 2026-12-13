cmake_minimum_required(VERSION 3.16)
project(robocon_control LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(robocon_core REQUIRED)

add_library(robocon_control SHARED
  src/robot_controller.cpp
)
target_include_directories(robocon_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(robocon_control PUBLIC
  rclcpp::rclcpp
  geometry_msgs::geometry_msgs
  std_msgs::std_msgs
  sensor_msgs::sensor_msgs
  nav_msgs::nav_msgs
  robocon_core::robocon_core
)

install(TARGETS robocon_control
  EXPORT export_robocon_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_robocon_control HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp geometry_msgs std_msgs sensor_msgs nav_msgs robocon_core)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_robocon_control test/test_robocon_control.cpp)
  target_link_libraries(test_robocon_control robocon_control)
endif()

ament_package()
