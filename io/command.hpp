#ifndef IO__COMMAND_HPP
#define IO__COMMAND_HPP

#include <string>
#include <vector>

namespace io
{
// [预测 ROI / M00] 哨兵专有的发射模式原本定义在 io/cboard.hpp，
// 但 cboard.hpp 会传递 <linux/can.h>，导致纯算法(Aimer/Shooter)无法离线编译。
// 本枚举与 CAN 无关，移到无硬件依赖的 command.hpp；cboard.hpp 已包含本头，行为不变。
enum ShootMode
{
  left_shoot,
  right_shoot,
  both_shoot
};
const std::vector<std::string> SHOOT_MODES = {"left_shoot", "right_shoot", "both_shoot"};

struct Command
{
  bool control;
  bool shoot;
  double yaw;
  double pitch;
  double horizon_distance = 0;  //无人机专有
};

}  // namespace io

#endif  // IO__COMMAND_HPP