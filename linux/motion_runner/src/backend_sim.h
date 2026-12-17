#pragma once
#include <rclcpp/rclcpp.hpp>

#include "backend.h"

// 가상 로봇이 아니거나 서비스가 없으면 예외
std::unique_ptr<Backend> make_sim_backend(rclcpp::Node::SharedPtr node, double tcp_offset_z,
                                          const std::string& joint_topic);
