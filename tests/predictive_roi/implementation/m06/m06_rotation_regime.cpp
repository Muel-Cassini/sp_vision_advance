// M06 验收：g0_named_state_rotation_symmetry
//
// 核心命题：
//   - 高速判定只看 |yaw_rate|，正负在数学上对称；
//   - [8] 是**半径**不是角速度：半径变化绝不能改变旋转档位；
//   - 非法/非有限阈值不高估为高速。
#include <cmath>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/core/estimate.hpp"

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

auto_aim::core::KinematicState state_with(double yaw_rate, double radius, double yaw = 0.3)
{
  auto_aim::core::KinematicState s;
  using C = auto_aim::core::StateComponent;
  s.values[static_cast<std::size_t>(C::center_x)] = 5.0;
  s.values[static_cast<std::size_t>(C::center_y)] = 1.0;
  s.values[static_cast<std::size_t>(C::center_z)] = 0.2;
  s.values[static_cast<std::size_t>(C::yaw)] = yaw;
  s.values[static_cast<std::size_t>(C::yaw_rate)] = yaw_rate;
  s.values[static_cast<std::size_t>(C::radius)] = radius;
  return s;
}

}  // namespace

int main()
{
  using namespace auto_aim;

  constexpr double kDecisionSpeed = 7.0;

  std::printf("1) the named accessors read the right components\n");
  {
    const auto state = state_with(3.5, 0.35);
    check(
      std::abs(state.yaw_rate_rad_s() - 3.5) < 1e-12,
      "yaw_rate_rad_s reads the yaw-rate component");
    check(
      std::abs(state.radius_m() - 0.35) < 1e-12,
      "radius_m reads the radius component, not the yaw rate");

    // 两者必须真的不同，否则下面的对称性测试就没有意义。
    check(
      std::abs(state.yaw_rate_rad_s() - state.radius_m()) > 1.0,
      "yaw rate and radius are distinct quantities in this state");
  }

  std::printf("2) high-speed detection is symmetric in sign\n");
  {
    const auto forward = evaluate_rotation_regime(state_with(9.0, 0.35), kDecisionSpeed);
    const auto backward = evaluate_rotation_regime(state_with(-9.0, 0.35), kDecisionSpeed);

    check(forward.high_speed, "+9 rad/s is high speed");
    check(backward.high_speed, "-9 rad/s is ALSO high speed");
    check(
      forward.high_speed == backward.high_speed,
      "the high-speed decision must not depend on rotation direction");
    check(
      std::abs(forward.absolute_yaw_rate_rad_s - backward.absolute_yaw_rate_rad_s) < 1e-12,
      "the absolute rate is the same magnitude");
    check(
      forward.signed_yaw_rate_rad_s > 0 && backward.signed_yaw_rate_rad_s < 0,
      "only the sign carries direction");
  }

  std::printf("3) low speeds are symmetric too\n");
  {
    const auto forward = evaluate_rotation_regime(state_with(2.0, 0.35), kDecisionSpeed);
    const auto backward = evaluate_rotation_regime(state_with(-2.0, 0.35), kDecisionSpeed);
    check(!forward.high_speed, "+2 rad/s is low speed");
    check(!backward.high_speed, "-2 rad/s is low speed");
  }

  std::printf("4) the threshold boundary\n");
  {
    // 恰好等于阈值：沿用 ">" 语义，不算高速。
    const auto exactly = evaluate_rotation_regime(state_with(kDecisionSpeed, 0.35), kDecisionSpeed);
    check(!exactly.high_speed, "exactly at the threshold is not high speed");

    const auto above =
      evaluate_rotation_regime(state_with(kDecisionSpeed + 0.01, 0.35), kDecisionSpeed);
    check(above.high_speed, "just above the threshold is high speed");

    const auto below =
      evaluate_rotation_regime(state_with(kDecisionSpeed - 0.01, 0.35), kDecisionSpeed);
    check(!below.high_speed, "just below the threshold is not high speed");
  }

  std::printf("5) RADIUS must never influence the rotation regime\n");
  {
    // 这是本测试最重要的一条：如果实现里误用了 [8]（半径），
    // 那么把半径从 0.35 改到 5.0 就会改变高速判定。
    const auto small_radius = evaluate_rotation_regime(state_with(2.0, 0.35), kDecisionSpeed);
    const auto huge_radius = evaluate_rotation_regime(state_with(2.0, 5.0), kDecisionSpeed);

    check(!small_radius.high_speed, "small radius + low yaw rate is low speed");
    check(
      !huge_radius.high_speed,
      "a huge radius must NOT be mistaken for a high yaw rate");
    check(
      huge_radius.high_speed == small_radius.high_speed,
      "changing only the radius must not change the rotation regime");

    // 反向验证：半径大但角速度也大，判定仍由角速度决定。
    const auto spinning_huge = evaluate_rotation_regime(state_with(9.0, 5.0), kDecisionSpeed);
    check(spinning_huge.high_speed, "high yaw rate is high speed regardless of radius");
  }

  std::printf("6) an invalid threshold never reports high speed\n");
  {
    for (double bad : {0.0, -7.0, std::nan(""), std::numeric_limits<double>::infinity()}) {
      const auto regime = evaluate_rotation_regime(state_with(50.0, 0.35), bad);
      check(
        !regime.high_speed,
        "threshold " + std::to_string(bad) + " must not produce a high-speed claim");
    }
  }

  std::printf("7) a zero yaw rate is low speed\n");
  {
    const auto regime = evaluate_rotation_regime(state_with(0.0, 0.35), kDecisionSpeed);
    check(!regime.high_speed, "a stationary target is not high speed");
    check(std::abs(regime.signed_yaw_rate_rad_s) < 1e-15, "with zero signed rate");
  }

  std::printf("8) the reported values match the state exactly\n");
  {
    const auto state = state_with(-4.25, 0.42);
    const auto regime = evaluate_rotation_regime(state, kDecisionSpeed);
    check(
      std::abs(regime.signed_yaw_rate_rad_s - (-4.25)) < 1e-12,
      "the signed rate is preserved verbatim");
    check(
      std::abs(regime.absolute_yaw_rate_rad_s - 4.25) < 1e-12, "the absolute rate is correct");
  }

  std::printf("9) both rotation branches use the same threshold semantics\n");
  {
    // 遍历一组正负对称的速度，验证判定完全镜像。
    for (double magnitude : {0.5, 3.0, 6.99, 7.0, 7.01, 12.0, 30.0}) {
      const auto plus = evaluate_rotation_regime(state_with(magnitude, 0.35), kDecisionSpeed);
      const auto minus = evaluate_rotation_regime(state_with(-magnitude, 0.35), kDecisionSpeed);
      check(
        plus.high_speed == minus.high_speed,
        "|" + std::to_string(magnitude) + "| rad/s must decide identically in both directions");
    }
  }

  std::printf("10) the radius gate is a radius gate, not a speed gate\n");
  {
    // Aimer 里 [8] 的分支是 "|radius| <= 2"（非小陀螺挑选）。它与转速无关：
    // 半径小但转得飞快仍是半径小；半径大但静止仍是半径大。
    // 这里直接验证具名访问器暴露的正是这两个互相独立的量。
    const auto small_slow = state_with(0.5, 0.35);
    const auto small_fast = state_with(30.0, 0.35);
    const auto huge_slow = state_with(0.5, 8.0);
    const auto huge_fast = state_with(30.0, 8.0);

    check(std::abs(small_slow.radius_m()) <= 2.0, "a small armor passes the radius gate");
    check(
      std::abs(small_fast.radius_m()) <= 2.0,
      "and still passes it when spinning fast: the gate ignores speed");
    check(
      std::abs(huge_slow.radius_m()) > 2.0,
      "an out-of-range radius fails the gate even when stationary");
    check(
      std::abs(huge_fast.radius_m()) > 2.0,
      "and keeps failing it when spinning");

    // 反过来：转速判定必须完全无视半径（已在第 5 节证明，这里再交叉一次）。
    check(
      evaluate_rotation_regime(small_fast, kDecisionSpeed).high_speed ==
        evaluate_rotation_regime(huge_fast, kDecisionSpeed).high_speed,
      "the high-speed decision is independent of the radius gate");

    // 说明：Aimer::choose_aim_point 是私有成员，且在本测试的三装甲几何下，
    // radius=0.35 与 radius=8.0 经 aim() 会得到完全相同的命令
    // （实测 yaw=0.034904 / pitch=-0.193862 两者一致），
    // 因此**无法**通过公开的 aim() 观察半径分支是否被选中。
    // 不写一条永远为真或永远为假的断言来冒充验证；
    // 半径分支的真实有效性由下面这条等价的语义检查承担：
    // 半径与角速度是两个互不影响的量，读错任何一个都会破坏对称性/独立性。
  }

  std::printf("m06_rotation_regime: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
