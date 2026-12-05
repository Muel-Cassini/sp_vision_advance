// M06 验收补充：旋转策略必须落在**真实 Aimer::aim** 上，而不是只落在辅助函数。
//
// 事实依据：
//   - 原实现用 ekf_x()[7] 判高速，但只认**正**角速度；负高速会悄悄退回低延时。
//   - 原实现用 ekf_x()[8]（radius）决定"是否小陀螺"，半径大但静止也被当成小陀螺。
// 修复后生产 aim() 用具名状态 + |yaw_rate|；旧逻辑保留为 aim_legacy_reference()
// 供对照，不参与生产路径。本测试直接观测 aim() 的输出命令与 debug_aim_point。
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <list>
#include <string>

#include "io/command.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/core/estimate.hpp"
#include "tasks/auto_aim/core/transaction.hpp"
#include "tasks/auto_aim/target.hpp"

namespace auto_aim
{
struct TargetTransactionProbe;
struct AimerChoiceProbe;
}

namespace auto_aim
{
struct TargetTransactionProbe
{
  static core::CommitReceipt commit_initial(
    Target & t, const observation::InitializationCandidate & c)
  {
    return t.commit_initial_estimate(c);
  }
};

struct AimerChoiceProbe
{
  static AimPoint choose(Aimer & aimer, Target & target, bool legacy)
  {
    return aimer.choose_aim_point(
      target, legacy ? Aimer::RotationPolicy::legacy_radius_gate
                     : Aimer::RotationPolicy::corrected_regime);
  }
};
}  // namespace auto_aim

namespace
{
int g_checks = 0;
int g_failures = 0;

void check(bool ok, const std::string & what)
{
  ++g_checks;
  if (!ok) {
    ++g_failures;
    std::printf("FAIL %s\n", what.c_str());
  }
}

constexpr double kHighSpeedDelay = 0.20;
constexpr double kLowSpeedDelay = 0.00;
constexpr double kDecisionSpeed = 5.0;

std::string write_config()
{
  const std::string path =
    std::string(M06_REPOSITORY_ROOT) + "/build/m06_aimer_rotation_policy.yaml";
  std::ofstream out(path);
  out << "yaw_offset: 0\n"
      << "pitch_offset: 0\n"
      << "comming_angle: 60\n"
      << "leaving_angle: 30\n"
      << "high_speed_delay_time: " << kHighSpeedDelay << "\n"
      << "low_speed_delay_time: " << kLowSpeedDelay << "\n"
      << "decision_speed: " << kDecisionSpeed << "\n";
  return path;
}

auto_aim::Armor make_armor()
{
  auto_aim::Armor armor(10, 0.9f, cv::Rect{600, 400, 40, 20},
                        std::vector<cv::Point2f>{{600, 400}, {640, 400}, {640, 420}, {600, 420}});
  armor.xyz_in_world = Eigen::Vector3d{0, 0, 0.1};
  armor.ypr_in_world = Eigen::Vector3d{0, 0, 0};
  armor.name = auto_aim::ArmorName::three;
  armor.type = auto_aim::ArmorType::small;
  armor.priority = auto_aim::ArmorPriority::first;
  return armor;
}

// 用正式初始化事务写入状态：旋转中心固定在 (-3,0)，初始装甲角 a=-0.9。
// 这样正/负转速、不同半径都作用在**同一套几何**上，便于比较策略。
auto_aim::Target make_target(
  std::chrono::steady_clock::time_point t, double yaw_rate, double radius, bool jumped = true,
  double initial_yaw = 0.0)
{
  auto_aim::Target target(
    make_armor(), t, radius, 4, Eigen::VectorXd::Constant(11, 0.01));
  auto_aim::observation::InitializationCandidate c;
  c.transaction.kind = auto_aim::core::CommitKind::initialization;
  c.transaction.key = auto_aim::core::FrameKey{2, 5};
  c.transaction.image_time = t;
  c.transaction.expected.state_revision = 0;
  c.transaction.expected.target_generation = 0;
  c.transaction.calibration_key = "cal-v1";
  c.transaction.geometry_catalog_revision = "geo-v1";

  auto & s = c.estimate;
  s.initialization = auto_aim::core::Initialization::valid;
  s.model.rules.kind = auto_aim::core::ModelKind::normal;
  s.model.armor_count = 4;
  s.model.armor_name = "three";
  s.model.geometry_catalog_revision = "geo-v1";
  using C = auto_aim::core::StateComponent;
  s.mean.values[static_cast<std::size_t>(C::center_x)] = -3.0;
  s.mean.values[static_cast<std::size_t>(C::center_z)] = 0.1;
  // 初始装甲角取 0：+w 与 -w 预测后的装甲板关于 x 轴镜像，
  // 使"延时相同 => 结果镜像"成为可判定的命题。
  s.mean.values[static_cast<std::size_t>(C::yaw)] = initial_yaw;
  s.mean.values[static_cast<std::size_t>(C::yaw_rate)] = yaw_rate;
  s.mean.values[static_cast<std::size_t>(C::radius)] = radius;
  for (std::size_t i = 0; i < auto_aim::core::state_dimension; ++i) {
    s.covariance[i][i] = 1e-4;
  }
  s.source_frame = c.transaction.key;
  s.state_time = t;
  s.last_accepted_observation_time = t;
  c.consumed_observation_ids = {7};

  const auto receipt = auto_aim::TargetTransactionProbe::commit_initial(target, c);
  if (receipt.failure != auto_aim::core::CommitFailure::none) {
    std::printf("FATAL: initialization commit failed (%d)\n", static_cast<int>(receipt.failure));
  }
  // Initialization deliberately clears old switch history. This fixture
  // explicitly models a subsequent switch when exercising the rotation policy.
  target.jumped = jumped;
  return target;
}

io::Command aim_once(
  auto_aim::Aimer & aimer, std::chrono::steady_clock::time_point t, double yaw_rate,
  double radius, bool legacy, bool jumped = true)
{
  std::list<auto_aim::Target> targets{make_target(t, yaw_rate, radius, jumped)};
  return legacy ? aimer.aim_legacy_reference(targets, t, 23.0, false)
                : aimer.aim(targets, t, 23.0, false);
}

double selected_armor_angle(const auto_aim::Aimer & aimer)
{
  return aimer.debug_aim_point.xyza[3];
}

bool close(double a, double b, double tolerance) { return std::abs(a - b) <= tolerance; }

// 每次都用**全新** Aimer 与全新目标：lock_id_ 是跨调用状态，
// 复用会把上一次的选择带进对照，导致"两条路径看起来一样"的假象。
auto_aim::AimPoint fresh_choice(
  const std::string & config, std::chrono::steady_clock::time_point t, double yaw_rate,
  double radius, double initial_yaw, bool legacy)
{
  auto_aim::Aimer fresh(config);
  auto target = make_target(t, yaw_rate, radius, true, initial_yaw);
  return auto_aim::AimerChoiceProbe::choose(fresh, target, legacy);
}

}  // namespace

int main()
{
  using namespace auto_aim;

  const std::string config = write_config();
  // 两个独立实例：lock_id_ 是跨调用状态，混用会让对照结果互相污染。
  Aimer aimer(config);
  Aimer reference_aimer(config);
  const std::chrono::steady_clock::time_point t0 =
    std::chrono::steady_clock::time_point{} + std::chrono::seconds(180);

  std::printf("1) production aim() treats +w and -w as the same high-speed regime\n");
  {
    // 单板目标：只观察延时引起的角度变化，不受多板选择影响。
    const auto forward = aim_once(aimer, t0, 8.0, 0.35, false, false);
    const double forward_pitch = forward.pitch;
    const double forward_yaw = forward.yaw;

    const auto backward = aim_once(aimer, t0, -8.0, 0.35, false, false);
    const double backward_pitch = backward.pitch;
    const double backward_yaw = backward.yaw;

    check(forward.control, "forward high-speed produces a command");
    check(backward.control, "backward high-speed produces a command");
    std::printf("   prod pitch +w=%.9f -w=%.9f yaw +w=%.6f -w=%.6f\n",
                forward_pitch, backward_pitch, forward_yaw, backward_yaw);
    check(
      close(forward_pitch, backward_pitch, 1e-12),
      "|+w| and |-w| choose the same high-speed delay (pitch matches exactly)");
    check(
      close(forward_yaw + backward_yaw, 0.0, 1e-6),
      "the two directions produce mirrored yaw (same delay, mirrored rotation)");
  }

  std::printf("2) the old reference is asymmetric in w and driven by the radius gate\n");
  {
    // 真实 aim()：小半径 + 8 rad/s。生产路径按转速进入小陀螺分支，
    // U 参考只看半径，仍走"最小夹角"分支 —— 两者选择的装甲板不同。
    auto corrected_target = make_target(t0, 8.0, 0.35, false, 2.17);
    std::list<auto_aim::Target> corrected_targets{corrected_target};
    const auto corrected_forward = aimer.aim(corrected_targets, t0, 23.0, false);
    std::list<auto_aim::Target> legacy_targets{make_target(t0, 8.0, 0.35, false, 2.17)};
    const auto legacy_forward =
      reference_aimer.aim_legacy_reference(legacy_targets, t0, 23.0, false);
    check(
      corrected_forward.control && legacy_forward.control,
      "both production and reference produce commands");

    const auto corrected_choice = fresh_choice(config, t0, 8.0, 0.35, 2.17, false);
    const auto legacy_choice = fresh_choice(config, t0, 8.0, 0.35, 2.17, true);
    std::printf(
      "   selected angle corrected=%.6f reference=%.6f\n", corrected_choice.xyza[3],
      legacy_choice.xyza[3]);
    check(
      corrected_choice.valid && legacy_choice.valid, "both corrected/reference choices are valid");
    check(
      !close(corrected_choice.xyza[3], legacy_choice.xyza[3], 1e-6),
      "the radius-gated reference does not reproduce the corrected high-speed choice");

    // U 参考自身仍然只对 +w 用高速延时：+w 与 -w 的旋转相位不同。
    std::list<auto_aim::Target> back_targets{make_target(t0, -8.0, 0.35, true, 2.17)};
    const auto legacy_backward =
      reference_aimer.aim_legacy_reference(back_targets, t0, 23.0, false);
    std::printf("   reference yaw +w=%.6f -w=%.6f\n", legacy_forward.yaw, legacy_backward.yaw);
    check(
      std::abs(legacy_forward.yaw + legacy_backward.yaw) > 1e-4,
      "the reference stays asymmetric: the high-speed delay applies only to +w");
  }

  std::printf("3) production aim() decides rotation from yaw rate, not radius\n");
  {
    // 真实 aim()：两个半径都必须能给出命令（半径只改变几何，不改变策略可用性）。
    const auto small = aim_once(aimer, t0, 8.0, 0.35, false);
    const auto large = aim_once(aimer, t0, 8.0, 8.0, false);
    check(small.control && large.control, "both radii produce real aim commands");

    // 同一转速、同一初始角，只换半径：
    //   生产路径两次都走小陀螺分支 -> 选中同一块板；
    //   U 参考在 |radius|<=2 与 >2 之间切换分支 -> 选中不同板。
    const auto corrected_small = fresh_choice(config, t0, 8.0, 0.35, 2.17, false);
    const auto corrected_large = fresh_choice(config, t0, 8.0, 8.0, 2.17, false);
    check(
      corrected_small.valid && corrected_large.valid, "both corrected choices are valid");
    std::printf(
      "   corrected angle small=%.6f large=%.6f\n", corrected_small.xyza[3],
      corrected_large.xyza[3]);
    check(
      close(corrected_small.xyza[3], corrected_large.xyza[3], 1e-12),
      "the corrected choice is identical for the same yaw rate at both radii");

    const auto legacy_small = fresh_choice(config, t0, 8.0, 0.35, 2.17, true);
    const auto legacy_large = fresh_choice(config, t0, 8.0, 8.0, 2.17, true);
    std::printf(
      "   reference angle small=%.6f large=%.6f\n", legacy_small.xyza[3],
      legacy_large.xyza[3]);
    check(
      !close(legacy_small.xyza[3], legacy_large.xyza[3], 1e-6),
      "the U reference still switches its branch on the radius");
  }

  std::printf("4) production delay really depends on the yaw rate\n");
  {
    const auto slow = aim_once(aimer, t0, 2.0, 0.35, false);
    const auto fast = aim_once(aimer, t0, 8.0, 0.35, false);
    check(slow.control, "low-speed command exists");
    check(
      std::abs(slow.pitch - fast.pitch) > 1e-6,
      "2 rad/s and 8 rad/s do not share a delay in production");
  }

  std::printf("m06_aimer_rotation_policy: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
