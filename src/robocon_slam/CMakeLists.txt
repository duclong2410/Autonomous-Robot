cmake_minimum_required(VERSION 3.16)
project(robocon_slam LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(robocon_core REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(robocon_slam SHARED
  src/slam_engine.cpp
)
target_include_directories(robocon_slam PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(robocon_slam PUBLIC
  rclcpp::rclcpp
  sensor_msgs::sensor_msgs
  nav_msgs::nav_msgs
  geometry_msgs::geometry_msgs
  tf2_ros::tf2_ros
  robocon_core::robocon_core
)

install(TARGETS robocon_slam
  EXPORT export_robocon_slam
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_robocon_slam HAS_LIBRARY_TARGET)
ament_export_include_directories(include ${EIGEN3_INCLUDE_DIRS})
ament_export_dependencies(rclcpp sensor_msgs nav_msgs geometry_msgs tf2_ros robocon_core)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_robocon_slam test/test_robocon_slam.cpp)
  target_link_libraries(test_robocon_slam robocon_slam)
endif()

ament_package()
