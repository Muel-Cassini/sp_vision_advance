#include "aimer.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"

namespace auto_aim
{
namespace
{
// 从 Target 的只读运动值取具名状态，不要求 corrected 资产快照。
// 不新增 Target 成员、不复制第二份运动模型：口径与正式状态完全一致。
std::optional<core::KinematicState> named_state_of(const Target & target)
{
  return target.motion_state();
}
}  // namespace

Aimer::Aimer(const std::string & config_path)
: left_yaw_offset_(std::nullopt), right_yaw_offset_(std::nullopt)
{
  auto yaml = YAML::LoadFile(config_path);
  yaw_offset_ = yaml["yaw_offset"].as<double>() / 57.3;        // degree to rad
  pitch_offset_ = yaml["pitch_offset"].as<double>() / 57.3;    // degree to rad
  comming_angle_ = yaml["comming_angle"].as<double>() / 57.3;  // degree to rad
  leaving_angle_ = yaml["leaving_angle"].as<double>() / 57.3;  // degree to rad
  high_speed_delay_time_ = yaml["high_speed_delay_time"].as<double>();
  low_speed_delay_time_ = yaml["low_speed_delay_time"].as<double>();
  decision_speed_ = yaml["decision_speed"].as<double>();
  if (yaml["left_yaw_offset"].IsDefined() && yaml["right_yaw_offset"].IsDefined()) {
    left_yaw_offset_ = yaml["left_yaw_offset"].as<double>() / 57.3;    // degree to rad
    right_yaw_offset_ = yaml["right_yaw_offset"].as<double>() / 57.3;  // degree to rad
    tools::logger()->info("[Aimer] successfully loading shootmode");
  }
}

// ===========================================================================
// [M06] 具名角速度判断
//
// 背景：原实现用 ekf_x()[7] 判高速、用 abs(ekf_x()[8]) 判小陀螺。
// 在 11 维状态里 [7] 是 yaw_rate、[8] 是 **radius**。两者相邻但语义完全不同，
// 把半径当角速度会让"车越大越认为转得快"，这是真实的物理错误。
//
// 本函数只从具名状态读取，两种旋转状态在数学上对称：
// 高速判定只看 |yaw_rate|，正负号只保留方向语义，不改变阈值比较。
// ===========================================================================
RotationRegime evaluate_rotation_regime(
  const core::KinematicState & state, double decision_speed_rad_s)
{
  RotationRegime regime;
  regime.signed_yaw_rate_rad_s = state.yaw_rate_rad_s();
  regime.absolute_yaw_rate_rad_s = std::abs(regime.signed_yaw_rate_rad_s);

  // 阈值必须是有限正值；非法阈值一律视为不可判定（不高估为高速）。
  if (!std::isfinite(decision_speed_rad_s) || decision_speed_rad_s <= 0) {
    regime.high_speed = false;
    return regime;
  }

  // 对称性：只比较绝对值。+8 rad/s 与 -8 rad/s 在"是否小陀螺"上完全相同。
  regime.high_speed = regime.absolute_yaw_rate_rad_s > decision_speed_rad_s;
  return regime;
}

io::Command Aimer::aim(
  std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  bool to_now)
{
  // 生产路径：具名状态 + |yaw_rate|，不再看半径猜转速。
  return aim_impl(std::move(targets), timestamp, bullet_speed, to_now,
                  RotationPolicy::corrected_regime);
}

io::Command Aimer::aim_legacy_reference(
  std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  bool to_now)
{
  return aim_impl(std::move(targets), timestamp, bullet_speed, to_now,
                  RotationPolicy::legacy_radius_gate);
}

io::Command Aimer::aim_legacy_reference(
  std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  io::ShootMode shoot_mode, bool to_now)
{
  double offset = yaw_offset_;
  if (shoot_mode == io::left_shoot && left_yaw_offset_) offset = *left_yaw_offset_;
  if (shoot_mode == io::right_shoot && right_yaw_offset_) offset = *right_yaw_offset_;
  auto command = aim_legacy_reference(std::move(targets), timestamp, bullet_speed, to_now);
  command.yaw += offset - yaw_offset_;
  return command;
}

io::Command Aimer::aim_impl(
  std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  bool to_now, RotationPolicy policy)
{
  if (targets.empty()) return {false, false, 0, 0};
  auto target = targets.front();

  auto ekf = target.ekf();

  // [7] 是 yaw_rate（不是半径）。生产路径按**绝对值**判定高速，
  // 正/负高速在"是否小陀螺"上完全对称，方向只影响选板。
  // U 参考路径保留原语义（只认正角速度），供对照测试。
  // 状态不存在或非有限时使用低延时；旧 Tracker 的合法状态也可读取。
  const std::optional<core::KinematicState> kinematic = named_state_of(target);
  const double yaw_rate_rad_s =
    kinematic.has_value() ? kinematic->yaw_rate_rad_s() : 0.0;
  bool use_high_speed_delay = false;
  if (kinematic.has_value()) {
    if (policy == RotationPolicy::corrected_regime) {
      use_high_speed_delay =
        evaluate_rotation_regime(*kinematic, decision_speed_).high_speed;
    } else {
      // 原实现：只有正向角速度超过阈值才算高速。
      use_high_speed_delay = yaw_rate_rad_s > decision_speed_;
    }
  }
  double delay_time =
    use_high_speed_delay ? high_speed_delay_time_ : low_speed_delay_time_;

  if (bullet_speed < 14) bullet_speed = 23;

  // 考虑detecor和tracker所消耗的时间，此外假设aimer的用时可忽略不计
  auto future = timestamp;
  if (to_now) {
    double dt;
    dt = tools::delta_time(std::chrono::steady_clock::now(), timestamp) + delay_time;
    future += std::chrono::microseconds(int(dt * 1e6));
    target.predict(future);
  }

  else {
    auto dt = 0.005 + delay_time;  //detector-aimer耗时0.005+发弹延时0.1
    // tools::logger()->info("dt is {:.4f} second", dt);
    future += std::chrono::microseconds(int(dt * 1e6));
    target.predict(future);
  }

  auto aim_point0 = choose_aim_point(target, policy);
  debug_aim_point = aim_point0;
  if (!aim_point0.valid) {
    // tools::logger()->debug("Invalid aim_point0.");
    return {false, false, 0, 0};
  }

  Eigen::Vector3d xyz0 = aim_point0.xyza.head(3);
  auto d0 = std::sqrt(xyz0[0] * xyz0[0] + xyz0[1] * xyz0[1]);
  tools::Trajectory trajectory0(bullet_speed, d0, xyz0[2]);
  if (trajectory0.unsolvable) {
    tools::logger()->debug(
      "[Aimer] Unsolvable trajectory0: {:.2f} {:.2f} {:.2f}", bullet_speed, d0, xyz0[2]);
    debug_aim_point.valid = false;
    return {false, false, 0, 0};
  }

  // 迭代求解飞行时间 (最多10次，收敛条件：相邻两次fly_time差 <0.001)
  bool converged = false;
  double prev_fly_time = trajectory0.fly_time;
  tools::Trajectory current_traj = trajectory0;
  std::vector<Target> iteration_target(10, target);  // 创建10个目标副本用于迭代预测

  for (int iter = 0; iter < 10; ++iter) {
    // 预测目标在 future + prev_fly_time 时刻的位置
    auto predict_time = future + std::chrono::microseconds(static_cast<int>(prev_fly_time * 1e6));
    iteration_target[iter].predict(predict_time);

    // 计算瞄准点
    auto aim_point = choose_aim_point(iteration_target[iter], policy);
    debug_aim_point = aim_point;
    if (!aim_point.valid) {
      return {false, false, 0, 0};
    }

    // 计算新弹道
    Eigen::Vector3d xyz = aim_point.xyza.head(3);
    double d = std::sqrt(xyz.x() * xyz.x() + xyz.y() * xyz.y());
    current_traj = tools::Trajectory(bullet_speed, d, xyz.z());

    // 检查弹道是否可解
    if (current_traj.unsolvable) {
      tools::logger()->debug(
        "[Aimer] Unsolvable trajectory in iter {}: speed={:.2f}, d={:.2f}, z={:.2f}", iter + 1,
        bullet_speed, d, xyz.z());
      debug_aim_point.valid = false;
      return {false, false, 0, 0};
    }

    // 检查收敛条件
    if (std::abs(current_traj.fly_time - prev_fly_time) < 0.001) {
      converged = true;
      break;
    }
    prev_fly_time = current_traj.fly_time;
  }

  // 计算最终角度
  Eigen::Vector3d final_xyz = debug_aim_point.xyza.head(3);
  double yaw = std::atan2(final_xyz.y(), final_xyz.x()) + yaw_offset_;
  double pitch = -(current_traj.pitch + pitch_offset_);  //世界坐标系下pitch向上为负
  return {true, false, yaw, pitch};
}

io::Command Aimer::aim(
  std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  io::ShootMode shoot_mode, bool to_now)
{
  double yaw_offset;
  if (shoot_mode == io::left_shoot && left_yaw_offset_.has_value()) {
    yaw_offset = left_yaw_offset_.value();
  } else if (shoot_mode == io::right_shoot && right_yaw_offset_.has_value()) {
    yaw_offset = right_yaw_offset_.value();
  } else {
    yaw_offset = yaw_offset_;
  }

  auto command = aim(targets, timestamp, bullet_speed, to_now);
  command.yaw = command.yaw - yaw_offset_ + yaw_offset;

  return command;
}

AimPoint Aimer::choose_aim_point(const Target & target, RotationPolicy policy)
{
  Eigen::VectorXd ekf_x = target.ekf_x();
  std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
  auto armor_num = armor_xyza_list.size();
  // 如果装甲板未发生过跳变，则只有当前装甲板的位置已知
  if (!target.jumped) return {true, armor_xyza_list[0]};

  // 整车旋转中心的球坐标yaw
  auto center_yaw = std::atan2(ekf_x[2], ekf_x[0]);

  // 如果delta_angle为0，则该装甲板中心和整车中心的连线在世界坐标系的xy平面过原点
  std::vector<double> delta_angle_list;
  for (int i = 0; i < armor_num; i++) {
    auto delta_angle = tools::limit_rad(armor_xyza_list[i][3] - center_yaw);
    delta_angle_list.emplace_back(delta_angle);
  }

  // 不考虑小陀螺。
  // 注意：[8] 是 **radius**（米），原实现比较的是半径大小，不是角速度。
  // 这里改成具名读取以消除歧义，比较语义完全保持原样。
  const std::optional<core::KinematicState> state_for_radius = named_state_of(target);
  // 生产路径用**具名转速**判定"是否小陀螺"，不再用半径当转速：
  //   corrected_regime -> |yaw_rate| > decision_speed
  //   legacy_radius_gate -> 原实现的 |radius| <= 2（U 参考，仅测试对照）
  // 快照不可用时保持原行为：原实现读的是 ekf 里的半径，默认构造的 Target 半径为 0。
  const double radius_m = state_for_radius.has_value() ? state_for_radius->radius_m() : 0.0;
  bool small_radius_branch = false;
  if (policy == RotationPolicy::legacy_radius_gate) {
    small_radius_branch = std::abs(radius_m) <= 2;
  } else {
    // 没有快照就退回原半径语义（半径 0 -> 原会走小半径分支），不臆造转速。
    small_radius_branch =
      state_for_radius.has_value()
        ? !evaluate_rotation_regime(*state_for_radius, decision_speed_).high_speed
        : std::abs(radius_m) <= 2;
  }
  if (small_radius_branch && target.name != ArmorName::outpost) {
    // 选择在可射击范围内的装甲板
    std::vector<int> id_list;
    for (int i = 0; i < armor_num; i++) {
      if (std::abs(delta_angle_list[i]) > 60 / 57.3) continue;
      id_list.push_back(i);
    }
    // 绝无可能
    if (id_list.empty()) {
      tools::logger()->warn("Empty id list!");
      return {false, armor_xyza_list[0]};
    }

    // 锁定模式：防止在两个都呈45度的装甲板之间来回切换
    if (id_list.size() > 1) {
      int id0 = id_list[0], id1 = id_list[1];

      // 未处于锁定模式时，选择delta_angle绝对值较小的装甲板，进入锁定模式
      if (lock_id_ != id0 && lock_id_ != id1)
        lock_id_ = (std::abs(delta_angle_list[id0]) < std::abs(delta_angle_list[id1])) ? id0 : id1;

      return {true, armor_xyza_list[lock_id_]};
    }

    // 只有一个装甲板在可射击范围内时，退出锁定模式
    lock_id_ = -1;
    return {true, armor_xyza_list[id_list[0]]};
  }

  double coming_angle, leaving_angle;
  if (target.name == ArmorName::outpost) {
    coming_angle = 70 / 57.3;
    leaving_angle = 30 / 57.3;
  } else {
    coming_angle = comming_angle_;
    leaving_angle = leaving_angle_;
  }

  // 在小陀螺时，一侧的装甲板不断出现，另一侧的装甲板不断消失，显然前者被打中的概率更高。
  // 方向必须与上面的档位判定来自**同一份具名状态**：生产路径读 yaw_rate，
  // U 参考保持读原 ekf_x[7]（两者在正式路径上数值相同，但来源不同）。
  const double rotation_rate =
    (policy == RotationPolicy::corrected_regime && state_for_radius.has_value())
      ? state_for_radius->yaw_rate_rad_s()
      : ekf_x[7];
  for (int i = 0; i < armor_num; i++) {
    if (std::abs(delta_angle_list[i]) > coming_angle) continue;
    if (rotation_rate > 0 && delta_angle_list[i] < leaving_angle) return {true, armor_xyza_list[i]};
    if (rotation_rate < 0 && delta_angle_list[i] > -leaving_angle) return {true, armor_xyza_list[i]};
  }

  return {false, armor_xyza_list[0]};
}

}  // namespace auto_aim