cmake_minimum_required(VERSION 3.16)
project(motion_runner CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

# 공용 헤더는 저장소 최상위 motion/ 에 있다
set(MOTION_DIR ${CMAKE_SOURCE_DIR}/../../motion)
include_directories(${MOTION_DIR}/include src)

find_package(yaml-cpp REQUIRED)
set(RUNNER_SOURCES src/main.cpp src/config.cpp src/layout.cpp src/scene.cpp src/source_check.cpp src/so_file.cpp
    src/backend_fake.cpp)

add_executable(motion_child src/child.cpp src/sandbox.cpp)
target_link_libraries(motion_child dl)
add_executable(motion_runner_fake ${RUNNER_SOURCES})
target_link_libraries(motion_runner_fake yaml-cpp)
add_executable(layout_test tests/layout_test.cpp src/layout.cpp src/scene.cpp src/config.cpp)
target_link_libraries(layout_test yaml-cpp)
add_executable(source_check tests/source_check_main.cpp src/source_check.cpp)

# ROS 2 와 dsr_msgs2 를 source 한 터미널에서는 시뮬레이션과 ROS2 연결이 들어간 실행기도 만든다
find_package(rclcpp QUIET)
find_package(dsr_msgs2 QUIET)
if(rclcpp_FOUND AND dsr_msgs2_FOUND)
  find_package(ament_cmake REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(mujoco_ros2_control_msgs REQUIRED)
  find_package(jsoncpp REQUIRED)
  add_executable(motion_runner ${RUNNER_SOURCES} src/backend_sim.cpp src/ros_link.cpp)
  target_compile_definitions(motion_runner PRIVATE WITH_ROS)
  ament_target_dependencies(motion_runner rclcpp std_msgs sensor_msgs dsr_msgs2 mujoco_ros2_control_msgs)
  target_link_libraries(motion_runner yaml-cpp JsonCpp::JsonCpp)
endif()
