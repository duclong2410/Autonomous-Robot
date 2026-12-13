cmake_minimum_required(VERSION 3.16)
project(robocon_nav LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(robocon_core REQUIRED)
find_package(robocon_slam REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(robocon_nav SHARED
  src/planner_nav.cpp
)
target_include_directories(robocon_nav PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(robocon_nav PUBLIC
  rclcpp::rclcpp
  nav_msgs::nav_msgs
  geometry_msgs::geometry_msgs
  robocon_core::robocon_core
  robocon_slam::robocon_slam
)

install(TARGETS robocon_nav
  EXPORT export_robocon_nav
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_robocon_nav HAS_LIBRARY_TARGET)
ament_export_include_directories(include ${EIGEN3_INCLUDE_DIRS})
ament_export_dependencies(rclcpp nav_msgs geometry_msgs robocon_core robocon_slam)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_robocon_nav test/test_robocon_nav.cpp)
  target_link_libraries(test_robocon_nav robocon_nav)
endif()

ament_package()
