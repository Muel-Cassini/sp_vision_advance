// M01 主责验收：g0_model_candidate_bounds
//
// 必须证明：2/3/4 块模型按实际 armor_count 枚举，
// 4 块模型仅 id==1||id==3 使用长短轴偏移，未确认模型被拒绝。
//
// 期望值独立推导：直接从 h_armor_xyz 的**非被测形式**——
//   armor = center - r(cos a, sin a), z = center_z (+h)
// ——用三角恒等式重建，不调用被测的 enumerate_model_armors。

#include <cmath>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/core/estimate.hpp"
#include "tools/math_tools.hpp"

namespace
{

int g_failures = 0;
int g_checks = 0;

void check(bool condition, const std::string & message)
{
  ++g_checks;
  if (!condition)
  {
    ++g_failures;
    std::fprintf(stderr, "FAIL %s\n", message.c_str());
  }
}

auto_aim::core::EstimateSnapshot make_estimate(std::size_t armor_count, double yaw)
{
  auto_aim::core::EstimateSnapshot s;
  s.initialization = auto_aim::core::Initialization::valid;
  s.model.rules.kind = auto_aim::core::ModelKind::normal;
  s.model.armor_count = armor_count;

  // center=(1.0, 2.0, 0.5), yaw=yaw, r=0.25, l=0.03, h=-0.02
  const double values[11] = {1.0, 0.0, 2.0, 0.0, 0.5, 0.0, yaw, 0.0, 0.25, 0.03, -0.02};
  for (std::size_t i = 0; i < 11; ++i) s.mean.values[i] = values[i];
  for (std::size_t i = 0; i < 11; ++i) s.covariance[i][i] = 0.01;
  return s;
}

}  // namespace

int main()
{
  constexpr double kPi = 3.14159265358979323846;

  // -------------------------------------------------------------------
  // 1. 枚举数量必须等于模型块数（2/3/4）
  // -------------------------------------------------------------------
  std::printf("1) armor count matches the model\n");
  for (std::size_t count : {2u, 3u, 4u})
  {
    const auto estimate = make_estimate(count, 0.4);
    const auto armors = auto_aim::core::enumerate_model_armors(estimate);
    check(
      armors.size() == count,
      "model with " + std::to_string(count) + " armors must enumerate " +
        std::to_string(count) + " (got " + std::to_string(armors.size()) + ")");
  }

  // -------------------------------------------------------------------
  // 2. 角度按 2*pi/count 等分，且 yaw 被 limit_rad
  // -------------------------------------------------------------------
  std::printf("2) angles are evenly spaced by 2*pi/count\n");
  for (std::size_t count : {2u, 3u, 4u})
  {
    const double yaw = 0.4;
    const auto armors = auto_aim::core::enumerate_model_armors(make_estimate(count, yaw));
    for (std::size_t id = 0; id < armors.size(); ++id)
    {
      const double expected = tools::limit_rad(yaw + static_cast<double>(id) * 2.0 * kPi / count);
      check(
        std::abs(armors[id].yaw_rad - expected) < 1e-12,
        "count=" + std::to_string(count) + " id=" + std::to_string(id) +
          " yaw must be limit_rad(yaw + id*2pi/count)");
      check(
        armors[id].model_index == id,
        "armor model_index must equal its enumerated id");
    }
  }

  // -------------------------------------------------------------------
  // 3. 位置：center - r*(cos a, sin a)，与独立推导一致
  // -------------------------------------------------------------------
  std::printf("3) positions match the independent derivation\n");
  for (std::size_t count : {2u, 3u, 4u})
  {
    const double yaw = 1.1;
    const double cx = 1.0, cy = 2.0, cz = 0.5, r = 0.25, l = 0.03, h = -0.02;
    const auto armors = auto_aim::core::enumerate_model_armors(make_estimate(count, yaw));

    for (std::size_t id = 0; id < armors.size(); ++id)
    {
      const double angle = tools::limit_rad(yaw + static_cast<double>(id) * 2.0 * kPi / count);
      const bool long_short = (count == 4) && (id == 1 || id == 3);
      const double rr = long_short ? r + l : r;
      const double zz = long_short ? cz + h : cz;

      const double ex = cx - rr * std::cos(angle);
      const double ey = cy - rr * std::sin(angle);

      check(
        std::abs(armors[id].center_world_m[0] - ex) < 1e-12 &&
          std::abs(armors[id].center_world_m[1] - ey) < 1e-12,
        "count=" + std::to_string(count) + " id=" + std::to_string(id) +
          " xy must equal center - r(cos a, sin a)");
      check(
        std::abs(armors[id].center_world_m[2] - zz) < 1e-12,
        "count=" + std::to_string(count) + " id=" + std::to_string(id) +
          " z must equal center_z + (long_short ? h : 0)");
    }
  }

  // -------------------------------------------------------------------
  // 4. 关键边界：**只有 4 块模型**才应用长短轴偏移
  // -------------------------------------------------------------------
  std::printf("4) long/short axis offset applies only to the 4-armor model\n");
  {
    check(
      auto_aim::core::enumerate_model_armors(make_estimate(2, 0.0)).size() == 2,
      "2-armor model must enumerate 2");
    check(
      auto_aim::core::enumerate_model_armors(make_estimate(3, 0.0)).size() == 3,
      "3-armor model must enumerate 3");
    check(
      auto_aim::core::enumerate_model_armors(make_estimate(4, 0.0)).size() == 4,
      "4-armor model must enumerate 4");

    // 3 块模型即使 id==1 也**不能**使用 l/h 偏移；
    // 这是原实现在 use_l_h 里硬编码 (armor_num_==4) 的边界。
    {
      const auto three = auto_aim::core::enumerate_model_armors(make_estimate(3, 0.0));
      const auto four = auto_aim::core::enumerate_model_armors(make_estimate(4, 0.0));

      // 同一 yaw 下，3 块模型的 id=1 半径是 r，4 块模型是 r+l。
      // 用距离中心的水平距离反推实际使用的半径。
      const double cx = 1.0, cy = 2.0;
      const auto radius_of = [&](const auto & pose) {
        return std::hypot(pose.center_world_m[0] - cx, pose.center_world_m[1] - cy);
      };
      check(
        std::abs(radius_of(three[1]) - 0.25) < 1e-12,
        "3-armor id=1 must use radius r only (no long/short offset)");
      check(
        std::abs(radius_of(four[1]) - 0.28) < 1e-12,
        "4-armor id=1 must use r+l");
      check(
        std::abs(radius_of(four[0]) - 0.25) < 1e-12,
        "4-armor id=0 must use r only");
      check(
        std::abs(radius_of(four[3]) - 0.28) < 1e-12,
        "4-armor id=3 must use r+l");
      check(
        std::abs(radius_of(four[2]) - 0.25) < 1e-12,
        "4-armor id=2 must use r only");
    }
  }

  // -------------------------------------------------------------------
  // 5. 未确认模型 / 非法块数必须拒绝（返回空枚举）
  // -------------------------------------------------------------------
  std::printf("5) unknown model and illegal armor counts are rejected\n");
  {
    auto unknown = make_estimate(4, 0.0);
    unknown.model.rules.kind = auto_aim::core::ModelKind::unknown;
    check(
      auto_aim::core::enumerate_model_armors(unknown).empty(),
      "unknown model must enumerate nothing");
    check(
      auto_aim::core::validate_estimate(unknown) == auto_aim::core::EstimateFailure::invalid_model,
      "unknown model must fail validate_estimate");

    for (std::size_t bad : {0u, 1u, 5u, 8u})
    {
      auto e = make_estimate(4, 0.0);
      e.model.armor_count = bad;
      check(
        auto_aim::core::enumerate_model_armors(e).empty(),
        "armor_count=" + std::to_string(bad) + " must enumerate nothing");
      check(
        auto_aim::core::validate_estimate(e) == auto_aim::core::EstimateFailure::invalid_model,
        "armor_count=" + std::to_string(bad) + " must fail validate_estimate");
    }
  }

  // -------------------------------------------------------------------
  // 6. 协方差必须真正半正定：正对角不定矩阵不得放行
  // -------------------------------------------------------------------
  std::printf("6) indefinite covariance is rejected even with positive diagonal\n");
  {
    auto indefinite = make_estimate(4, 0.0);
    indefinite.covariance[0][0] = 1.0;
    indefinite.covariance[1][1] = 1.0;
    indefinite.covariance[0][1] = 2.0;
    indefinite.covariance[1][0] = 2.0;
    check(
      auto_aim::core::validate_estimate(indefinite) ==
        auto_aim::core::EstimateFailure::invalid_covariance,
      "a positive-diagonal indefinite covariance must be rejected");

    auto singular = make_estimate(4, 0.0);
    for (std::size_t i = 0; i < auto_aim::core::state_dimension; ++i)
      for (std::size_t j = 0; j < auto_aim::core::state_dimension; ++j)
        singular.covariance[i][j] = 0.0;
    check(
      auto_aim::core::validate_estimate(singular) == auto_aim::core::EstimateFailure::none,
      "a legal singular covariance (zero P) must still be accepted");
  }

  std::printf("m01_model_enumeration: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
