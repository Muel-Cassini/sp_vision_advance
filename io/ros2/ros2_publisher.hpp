#pragma once
#include "ros2.hpp"
#include <rclcpp/rclcpp.hpp>
namespace io {
template <typename T>
auto ROS2::create_publisher(const std::string & node_name, const std::string & topic_name, size_t queue_size)
{
  auto node = std::make_shared<rclcpp::Node>(node_name);
  auto publisher = node->create_publisher<T>(topic_name, queue_size);
  std::thread([node]() { rclcpp::spin(node); }).detach();
  return publisher;
}
}
