cmake_minimum_required(VERSION 3.16)
project(robocon_mission LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(robocon_core REQUIRED)
find_package(robocon_control REQUIRED)
find_package(robocon_vision REQUIRED)
find_package(robocon_slam REQUIRED)
find_package(robocon_nav REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

add_library(robocon_mission_lib SHARED
  src/mission_base.cpp
)
target_include_directories(robocon_mission_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(robocon_mission_lib PUBLIC
  rclcpp::rclcpp
  rosgraph_msgs::rosgraph_msgs
  std_msgs::std_msgs
  sensor_msgs::sensor_msgs
  nav_msgs::nav_msgs
  geometry_msgs::geometry_msgs
  vision_msgs::vision_msgs
  tf2_ros::tf2_ros
  robocon_core::robocon_core
  robocon_control::robocon_control
  robocon_vision::robocon_vision
  robocon_slam::robocon_slam
  robocon_nav::robocon_nav
)

add_executable(tr_node src/tr_node.cpp)
target_link_libraries(tr_node robocon_mission_lib)

add_executable(br_node src/br_node.cpp)
target_link_libraries(br_node robocon_mission_lib)

install(TARGETS robocon_mission_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS tr_node br_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_robocon_mission test/test_robocon_mission.cpp)
  target_link_libraries(test_robocon_mission robocon_mission_lib)
  target_compile_definitions(test_robocon_mission PRIVATE MISSION_SRC_DIR="${CMAKE_CURRENT_SOURCE_DIR}/src")
endif()

ament_package()
