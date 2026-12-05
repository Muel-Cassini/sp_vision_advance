#ifndef IO__ROS2_HPP
#define IO__ROS2_HPP

#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace io
{
class Publish2Nav;
class Subscribe2Nav;
class ROS2
{
public:
  ROS2();

  ~ROS2();

  void publish(const Eigen::Vector4d & target_pos);

  std::vector<int8_t> subscribe_enemy_status();

  std::vector<int8_t> subscribe_autoaim_target();

  // Definition lives in ros2_publisher.hpp for callers needing typed publishers.
  template <typename T>
  auto create_publisher(const std::string & node_name, const std::string & topic_name, size_t queue_size);

private:
  std::shared_ptr<Publish2Nav> publish2nav_;
  std::shared_ptr<Subscribe2Nav> subscribe2nav_;

  std::unique_ptr<std::thread> publish_spin_thread_;
  std::unique_ptr<std::thread> subscribe_spin_thread_;
};

}  // namespace io
#endif