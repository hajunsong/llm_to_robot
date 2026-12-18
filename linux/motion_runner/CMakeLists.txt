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
set(RUNNER_SOURCES src/main.cpp src/config.cpp src/layout.cpp src/scene.cpp src/so_file.cpp src/backend_fake.cpp)

add_executable(motion_child src/child.cpp src/sandbox.cpp)
target_link_libraries(motion_child dl)
set_target_properties(motion_child PROPERTIES ENABLE_EXPORTS ON)  # so 가 찾는 두산의 C 함수를 자식이 채운다
add_executable(motion_runner_fake ${RUNNER_SOURCES})
target_link_libraries(motion_runner_fake yaml-cpp)
add_executable(layout_test tests/layout_test.cpp src/layout.cpp src/scene.cpp src/config.cpp)
target_link_libraries(layout_test yaml-cpp)

# ROS 2 와 doosan-robot2 워크스페이스를 source 한 터미널에서는 DRFL 과 ROS2 연결이 들어간 실행기도 만든다.
# DRFL(두산 C++ 라이브러리)은 doosan-robot2 의 dsr_common2 에 들어 있다. 정적 라이브러리와 Poco 를 함께 건다
find_package(rclcpp QUIET)
find_package(dsr_common2 QUIET)
if(rclcpp_FOUND AND dsr_common2_FOUND)
  find_package(ament_cmake REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(mujoco_ros2_control_msgs REQUIRED)
  find_package(jsoncpp REQUIRED)
  get_target_property(DRFL_INCLUDE dsr_common2::drfl INTERFACE_INCLUDE_DIRECTORIES)
  get_target_property(DRFL_LIBS dsr_common2::drfl INTERFACE_LINK_LIBRARIES)
  # DRFL 함수를 그대로 쓰는 코드의 전달 코드를 두산 헤더에서 만든다 (자식 쪽과 실행기 쪽)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(DRFL_GEN ${CMAKE_BINARY_DIR}/drfl_gen)
  list(GET DRFL_INCLUDE 0 DRFL_HEADER_DIR)
  add_custom_command(
    OUTPUT ${DRFL_GEN}/drfl_stubs.inc ${DRFL_GEN}/drfl_dispatch.inc ${DRFL_GEN}/drfl_names.inc ${DRFL_GEN}/drfl_enums.inc
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/gen_drfl.py ${DRFL_HEADER_DIR} ${DRFL_GEN}
    DEPENDS tools/gen_drfl.py ${DRFL_HEADER_DIR}/DRFLEx.h)
  add_custom_target(drfl_gen DEPENDS ${DRFL_GEN}/drfl_stubs.inc)
  add_dependencies(motion_child drfl_gen)
  target_compile_definitions(motion_child PRIVATE WITH_DRFL)
  target_include_directories(motion_child SYSTEM PRIVATE ${DRFL_INCLUDE})
  target_include_directories(motion_child PRIVATE ${DRFL_GEN})
  add_executable(motion_runner ${RUNNER_SOURCES} src/backend_drfl.cpp src/drfl_pass.cpp src/ros_link.cpp src/frames.cpp)
  add_dependencies(motion_runner drfl_gen)
  target_include_directories(motion_runner PRIVATE ${DRFL_GEN})
  target_compile_definitions(motion_runner PRIVATE WITH_ROS)
  target_include_directories(motion_runner SYSTEM PRIVATE ${DRFL_INCLUDE})  # SYSTEM: 두산 헤더의 경고는 보지 않는다
  ament_target_dependencies(motion_runner rclcpp std_msgs sensor_msgs mujoco_ros2_control_msgs)
  target_link_libraries(motion_runner yaml-cpp JsonCpp::JsonCpp ${DRFL_LIBS})
endif()
