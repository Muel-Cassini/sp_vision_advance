// M06 验收：g3_aimer_copy_no_tracker_mutation
//
// 核心命题：
//   - Aimer 只消费目标副本，不得改动 Tracker 的状态（D-2 的唯一写入点）；
//   - 调用 aim 前后，目标的 EKF 均值/状态游标/装甲列表逐项不变；
//   - 同一目标连续两次 aim 得到同样的结果（幂等）。
#include <cmath>
#include <cstdio>
#include <list>
#include <string>

#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/target.hpp"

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

// 用 Armor 构造函数建立 Target：
// Target(double,double,double,double) 不初始化成员（M01 已标记），
// 用它会得到未定义行为，不能作为验收夹具。
auto_aim::Armor make_armor(double x, double y, double z, double yaw)
{
  auto_aim::Armor armor(10, 0.9f, cv::Rect{600, 400, 40, 20},
                        std::vector<cv::Point2f>{{600, 400}, {640, 400}, {640, 420}, {600, 420}});
  armor.xyz_in_world = Eigen::Vector3d{x, y, z};
  armor.ypr_in_world = Eigen::Vector3d{yaw, 0.0, 0.0};
  armor.name = auto_aim::ArmorName::three;
  armor.type = auto_aim::ArmorType::small;
  armor.priority = auto_aim::ArmorPriority::first;
  return armor;
}

std::list<auto_aim::Target> make_targets()
{
  const auto armor = make_armor(6.0, 0.0, 0.2, 0.0);
  return std::list<auto_aim::Target>{auto_aim::Target(
    armor, std::chrono::steady_clock::now(), 0.35, 3, Eigen::VectorXd{{1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1}})};
}

}  // namespace

int main()
{
  using namespace auto_aim;

  const std::string config = std::string(M06_REPOSITORY_ROOT) + "/configs/standard3.yaml";
  Aimer aimer(config);

  std::printf("1) aim() takes targets by value, so it cannot mutate the tracker\n");
  {
    auto targets = make_targets();
    const auto & target = targets.front();

    const auto x_before = target.ekf_x();
    const auto cursor_before = target.commit_cursor();
    const auto armor_count_before = target.armor_count();

    const auto command = aimer.aim(targets, std::chrono::steady_clock::now(), 25.0);
    (void)command;
    check(target.ekf_x().size() == x_before.size(), "the EKF dimension is unchanged");
    for (int i = 0; i < x_before.size(); ++i) {
      check(
        target.ekf_x()[i] == x_before[i],
        "state component " + std::to_string(i) + " is untouched by aim()");
    }
    check(
      target.commit_cursor().state_revision == cursor_before.state_revision,
      "the commit cursor revision is untouched: aim must not be a second write point");
    check(
      target.commit_cursor().target_generation == cursor_before.target_generation,
      "and neither is the target generation");
    check(
      target.armor_count() == armor_count_before, "the model is unchanged");
  }

  std::printf("2) the list itself is unchanged after aim()\n");
  {
    auto targets = make_targets();
    targets.push_back(make_targets().front());

    const auto size_before = targets.size();
    const auto first_x_before = targets.front().ekf_x();
    aimer.aim(targets, std::chrono::steady_clock::now(), 25.0);

    check(targets.size() == size_before, "the caller's list keeps its size");
    check(
      targets.front().ekf_x() == first_x_before, "and its first element is unchanged");
  }

  std::printf("3) aiming twice on copies gives the same command\n");
  {
    const auto now = std::chrono::steady_clock::now();

    auto first_pass = make_targets();
    const auto first = aimer.aim(first_pass, now, 25.0);

    auto second_pass = make_targets();
    const auto second = aimer.aim(second_pass, now, 25.0);

    check(first.shoot == second.shoot, "the shooting decision is reproducible");
    check(first.control == second.control, "the control decision is reproducible");
    check(
      std::abs(first.yaw - second.yaw) < 1e-12, "the yaw command is identical");
    check(
      std::abs(first.pitch - second.pitch) < 1e-12, "the pitch command is identical");
  }

  std::printf("4) an empty target list never produces a shot\n");
  {
    std::list<Target> empty;
    const auto command = aimer.aim(empty, std::chrono::steady_clock::now(), 25.0);
    check(!command.shoot, "no targets means no shot");
    check(!command.control, "and no control output");
  }

  std::printf("5) the tracked state survives a full aim cycle\n");
  {
    // 模拟"一帧只写一次、Aimer 只读"的完整顺序。
    auto targets = make_targets();
    const auto x_before = targets.front().ekf_x();

    // Aimer 可能被调用多次（例如计算弹道迭代），状态必须不变。
    for (int i = 0; i < 3; ++i) {
      aimer.aim(targets, std::chrono::steady_clock::now(), 25.0);
      check(
        targets.front().ekf_x() == x_before,
        "aim call " + std::to_string(i) + " leaves the tracked state intact");
    }
  }

  std::printf("m06_aimer_copy: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
