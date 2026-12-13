cmake_minimum_required(VERSION 3.16)
project(robocon_judge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(robocon_core REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GZ_TRANSPORT REQUIRED gz-transport13)
pkg_check_modules(GZ_MSGS REQUIRED gz-msgs10)
pkg_check_modules(YAML_CPP REQUIRED yaml-cpp)

add_library(robocon_judge_lib SHARED
  src/judge_engine.cpp
)
target_include_directories(robocon_judge_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIRS}
)
target_link_libraries(robocon_judge_lib PUBLIC
  robocon_core::robocon_core
  ${YAML_CPP_LIBRARIES}
)

# Standalone Gazebo Transport binaries (system gz-transport13, zero rclcpp dependency)
add_executable(robocon_judge_node src/robocon_judge_node.cpp)
target_include_directories(robocon_judge_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${GZ_TRANSPORT_INCLUDE_DIRS}
  ${GZ_MSGS_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
target_link_directories(robocon_judge_node PRIVATE
  ${GZ_TRANSPORT_LIBRARY_DIRS}
  ${GZ_MSGS_LIBRARY_DIRS}
)
target_link_libraries(robocon_judge_node
  robocon_judge_lib
  ${GZ_TRANSPORT_LIBRARIES}
  ${GZ_MSGS_LIBRARIES}
  ${OpenCV_LIBS}
)

add_executable(robocon_judge_offline src/robocon_judge_offline.cpp)
target_link_libraries(robocon_judge_offline robocon_judge_lib)

add_executable(robocon_sim_sensors src/robocon_sim_sensors.cpp)
target_include_directories(robocon_sim_sensors PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${GZ_TRANSPORT_INCLUDE_DIRS}
  ${GZ_MSGS_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
target_link_directories(robocon_sim_sensors PRIVATE
  ${GZ_TRANSPORT_LIBRARY_DIRS}
  ${GZ_MSGS_LIBRARY_DIRS}
)
target_link_libraries(robocon_sim_sensors
  robocon_core::robocon_core
  ${GZ_TRANSPORT_LIBRARIES}
  ${GZ_MSGS_LIBRARIES}
  ${OpenCV_LIBS}
  pthread
)

install(TARGETS robocon_judge_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS robocon_judge_node robocon_judge_offline robocon_sim_sensors
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_judge_engine test/test_judge_engine.cpp)
  target_link_libraries(test_judge_engine robocon_judge_lib)
endif()

ament_package()
