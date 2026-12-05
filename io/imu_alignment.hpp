#ifndef IO__IMU_ALIGNMENT_HPP
#define IO__IMU_ALIGNMENT_HPP

// [预测 ROI / M02] IMU 查询元数据的无硬件依赖归属头。
//
// 该结构原本定义在 io/cboard.hpp 中，但 cboard.hpp 会传递 <linux/can.h>，
// 使得 core::make_aligned_pose 无法在离线/非 Linux 环境编译与测试。
// 它本身只是纯数据（四元数 + 时间戳 + 包围标志），与 CAN 无关，故上移至此。
//
// 行为不变：cboard.hpp 包含本头，所有既有 cboard.hpp 使用者仍可见 ImuAlignment。

#include <Eigen/Geometry>
#include <chrono>

namespace io
{
// 通用 IMU 查询元数据；不把 CAN 接收时刻称作设备采样时刻。
struct ImuAlignment
{
  Eigen::Quaterniond q;
  std::chrono::steady_clock::time_point requested_time;
  std::chrono::steady_clock::time_point host_receive_before;
  std::chrono::steady_clock::time_point host_receive_after;
  bool bracketed = false;
};
}  // namespace io

#endif  // IO__IMU_ALIGNMENT_HPP
