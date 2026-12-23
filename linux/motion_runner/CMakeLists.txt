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
  # 두산 묶음 (robots/doosan_m1013): 연결부, 규칙 대조, 전달 코드를 만드는 스크립트
  set(DOOSAN_BUNDLE ${CMAKE_SOURCE_DIR}/../../robots/doosan_m1013/runner)
  set(DRFL_GEN ${CMAKE_BINARY_DIR}/drfl_gen)
  list(GET DRFL_INCLUDE 0 DRFL_HEADER_DIR)
  add_custom_command(
    OUTPUT ${DRFL_GEN}/stubs_doosan.inc ${DRFL_GEN}/dispatch_doosan.inc ${DRFL_GEN}/names_doosan.inc ${DRFL_GEN}/enums_doosan.inc
    COMMAND ${Python3_EXECUTABLE} ${DOOSAN_BUNDLE}/gen_doosan.py ${DRFL_HEADER_DIR} ${DRFL_GEN}
    DEPENDS ${DOOSAN_BUNDLE}/gen_doosan.py ${DRFL_HEADER_DIR}/DRFLEx.h)
  add_custom_target(drfl_gen DEPENDS ${DRFL_GEN}/stubs_doosan.inc)
  add_dependencies(motion_child drfl_gen)
  target_compile_definitions(motion_child PRIVATE WITH_DRFL)
  target_include_directories(motion_child SYSTEM PRIVATE ${DRFL_INCLUDE})
  target_include_directories(motion_child PRIVATE ${DOOSAN_BUNDLE} ${DRFL_GEN})
  add_executable(motion_runner ${RUNNER_SOURCES} ${DOOSAN_BUNDLE}/backend_doosan.cpp ${DOOSAN_BUNDLE}/pass_doosan.cpp
                 src/ros_link.cpp src/frames.cpp)
  add_dependencies(motion_runner drfl_gen)
  target_include_directories(motion_runner PRIVATE ${DOOSAN_BUNDLE} ${DRFL_GEN})
  target_compile_definitions(motion_runner PRIVATE WITH_ROS)
  target_include_directories(motion_runner SYSTEM PRIVATE ${DRFL_INCLUDE})  # SYSTEM: 두산 헤더의 경고는 보지 않는다
  ament_target_dependencies(motion_runner rclcpp std_msgs sensor_msgs mujoco_ros2_control_msgs)
  target_link_libraries(motion_runner yaml-cpp JsonCpp::JsonCpp ${DRFL_LIBS})

  # FAIRINO 묶음 (robots/fairino_fr3, docs/05). SDK 는 저장소에 없다. 받아서 빌드한 폴더를 주면 넣는다:
  #   cmake -S . -B build -DFAIRINO_SDK=<fairino-cpp-sdk 를 받은 폴더>
  set(FAIRINO_SDK "" CACHE PATH "fairino-cpp-sdk 를 받아 libfairino 를 빌드한 폴더")
  if(FAIRINO_SDK)
    set(FR_BUNDLE ${CMAKE_SOURCE_DIR}/../../robots/fairino_fr3/runner)
    set(FR_INCLUDE ${FAIRINO_SDK}/libfairino/src/include/Robot-EN)
    set(FR_LIB ${FAIRINO_SDK}/libfairino/LinuxBuild/bin/libfairino.so)
    if(NOT EXISTS ${FR_INCLUDE}/robot.h OR NOT EXISTS ${FR_LIB})
      message(FATAL_ERROR "FAIRINO_SDK 에 헤더나 라이브러리가 없음: ${FR_INCLUDE}/robot.h, ${FR_LIB}")
    endif()
    set(FR_GEN ${CMAKE_BINARY_DIR}/fr_gen)
    add_custom_command(
      OUTPUT ${FR_GEN}/stubs_fairino.inc ${FR_GEN}/dispatch_fairino.inc ${FR_GEN}/names_fairino.inc
      COMMAND ${Python3_EXECUTABLE} ${FR_BUNDLE}/gen_fairino.py ${FR_INCLUDE} ${FR_LIB} ${FR_GEN}
      DEPENDS ${FR_BUNDLE}/gen_fairino.py ${FR_INCLUDE}/robot.h ${FR_LIB})
    add_custom_target(fr_gen DEPENDS ${FR_GEN}/stubs_fairino.inc)
    add_dependencies(motion_child fr_gen)
    add_dependencies(motion_runner fr_gen)
    target_compile_definitions(motion_child PRIVATE WITH_FAIRINO)
    target_compile_definitions(motion_runner PRIVATE WITH_FAIRINO)
    target_include_directories(motion_child SYSTEM PRIVATE ${FR_INCLUDE})  # SYSTEM: SDK 헤더의 경고는 보지 않는다
    target_include_directories(motion_runner SYSTEM PRIVATE ${FR_INCLUDE})
    target_include_directories(motion_child PRIVATE ${FR_BUNDLE} ${FR_GEN})
    target_include_directories(motion_runner PRIVATE ${FR_BUNDLE} ${FR_GEN})
    target_sources(motion_runner PRIVATE ${FR_BUNDLE}/backend_fairino.cpp ${FR_BUNDLE}/pass_fairino.cpp)
    target_link_libraries(motion_runner ${FR_LIB})  # 자식에는 걸지 않는다
    set_target_properties(motion_runner PROPERTIES BUILD_RPATH ${FAIRINO_SDK}/libfairino/LinuxBuild/bin)
    # 가상 제어기의 공구 좌표를 robot.yaml 값으로 맞추는 준비 프로그램
    add_executable(fr_set_tool ${FR_BUNDLE}/set_tool_fairino.cpp ${FR_BUNDLE}/backend_fairino.cpp)
    target_include_directories(fr_set_tool SYSTEM PRIVATE ${FR_INCLUDE})
    target_include_directories(fr_set_tool PRIVATE ${FR_BUNDLE} src)
    ament_target_dependencies(fr_set_tool rclcpp std_msgs sensor_msgs mujoco_ros2_control_msgs)
    target_link_libraries(fr_set_tool yaml-cpp ${FR_LIB})
    set_target_properties(fr_set_tool PROPERTIES BUILD_RPATH ${FAIRINO_SDK}/libfairino/LinuxBuild/bin)
  endif()
endif()
