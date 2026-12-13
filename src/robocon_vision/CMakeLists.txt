cmake_minimum_required(VERSION 3.16)
project(robocon_vision LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(robocon_core REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(robocon_vision SHARED
  src/vision_pipeline.cpp
)
target_include_directories(robocon_vision PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(robocon_vision PUBLIC
  ${OpenCV_LIBS}
  rclcpp::rclcpp
  sensor_msgs::sensor_msgs
  vision_msgs::vision_msgs
  geometry_msgs::geometry_msgs
  tf2_ros::tf2_ros
  robocon_core::robocon_core
)

install(TARGETS robocon_vision
  EXPORT export_robocon_vision
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_robocon_vision HAS_LIBRARY_TARGET)
ament_export_include_directories(include ${OpenCV_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})
ament_export_dependencies(rclcpp sensor_msgs vision_msgs geometry_msgs tf2_ros robocon_core)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_robocon_vision test/test_robocon_vision.cpp)
  target_link_libraries(test_robocon_vision robocon_vision)
endif()

ament_package()
