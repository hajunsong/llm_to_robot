#pragma once
#include <rclcpp/rclcpp.hpp>

#include "backend.h"

// 두산 컨트롤러에 DRFL 로 직접 연결한다. 가상 로봇이 아니거나 연결하지 못하면 예외.
// mujoco_joint_topic: MuJoCo 팔의 관절 자세. 이동마다 MuJoCo 팔이 다 올 때까지 기다리는 데 쓴다
std::unique_ptr<Backend> make_drfl_backend(rclcpp::Node::SharedPtr node, double tcp_offset_z,
                                           const std::string& mujoco_joint_topic, const std::string& host, int port);
