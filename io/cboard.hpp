#ifndef IO__CBOARD_HPP
#define IO__CBOARD_HPP

#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "io/command.hpp"
#include "io/imu_alignment.hpp"
#include "io/pose_history.hpp"
#include <memory>

struct can_frame;
#include "tools/logger.hpp"
#include "tools/thread_safe_queue.hpp"

namespace io
{
class SocketCAN;
enum Mode
{
  idle,
  auto_aim,
  small_buff,
  big_buff,
  outpost
};
const std::vector<std::string> MODES = {"idle", "auto_aim", "small_buff", "big_buff", "outpost"};

// [预测 ROI / M00] ShootMode/SHOOT_MODES 已移至 io/command.hpp（无硬件依赖）。
// 本头包含 command.hpp，故此处包含 cboard.hpp 的翻译单元仍可见这两个符号。

// [预测 ROI / M02] ImuAlignment 已移至 io/imu_alignment.hpp（无硬件依赖）。
// 本头包含它，故既有 cboard.hpp 使用者仍可见该结构，行为不变。

class CBoard
{
public:
  double bullet_speed;
  Mode mode;
  ShootMode shoot_mode;
  double ft_angle;  //无人机专有

  CBoard(const std::string & config_path);
  ~CBoard();

  Eigen::Quaterniond imu_at(std::chrono::steady_clock::time_point timestamp);

  // 有截止时间的非消费式历史查询；超时/无包围样本返回 nullopt。
  // corrected 路径改用 ImuHistory 的非消费式查询；本帧 PnP/ROI 共用返回结果。
  // 不为 ROI 再消耗一轮旧队列；原 imu_at 保留给 upstream_reference。
  std::optional<ImuAlignment> imu_at_with_metadata(
    std::chrono::steady_clock::time_point timestamp,
    std::chrono::steady_clock::time_point deadline);

  void send(Command command) const;

private:
  struct IMUData
  {
    Eigen::Quaterniond q;
    std::chrono::steady_clock::time_point timestamp;
  };

  tools::ThreadSafeQueue<IMUData> queue_;  // 必须在can_之前初始化，否则存在死锁的可能
  ImuHistory pose_history_{5000, auto_aim::core::Seconds{5.0}};
  std::unique_ptr<SocketCAN> can_;
  IMUData data_ahead_;
  IMUData data_behind_;

  int quaternion_canid_, bullet_speed_canid_, send_canid_;

  void callback(const can_frame & frame);

  std::string read_yaml(const std::string & config_path);
};

}  // namespace io

#endif  // IO__CBOARD_HPP
