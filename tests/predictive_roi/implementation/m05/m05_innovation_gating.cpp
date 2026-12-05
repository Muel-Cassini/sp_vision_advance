// M05 验收：g0_prior_innovation_statistics
//
// 核心命题：
//   - NIS = r^T S^-1 r，r = z - h(x_prior)，S = H P_prior H^T + R；
//   - 4 维 95% 上分位阈值是 9.487729，不是 0.711；
//   - 无 prior 时不做 NIS；无真值时不输出 NEES；
//   - 门控在**更新前**用先验计算，不能用后验结果倒推。
#include <cmath>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/core/estimate.hpp"
#include "tasks/auto_aim/observation/association.hpp"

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

void check_close(double a, double b, double tol, const std::string & what)
{
  ++g_checks;
  if (!(std::abs(a - b) <= tol)) {
    ++g_failures;
    std::printf("FAIL %s (got %.10g, expected %.10g, tol %.3g)\n", what.c_str(), a, b, tol);
  }
}

// 单位先验协方差 + 单位 R时，NIS 就等于残差平方和，便于解析验证。
auto_aim::core::StateCovariance identity_covariance()
{
  auto_aim::core::StateCovariance c{};
  for (std::size_t i = 0; i < auto_aim::core::state_dimension; ++i) c[i][i] = 1.0;
  return c;
}

// 只让 H 命中 yaw 分量，使 S = H H^T + R 可手算。
auto_aim::observation::MeasurementJacobian identity_jacobian()
{
  auto_aim::observation::MeasurementJacobian H{};
  for (std::size_t r = 0; r < 4; ++r) H[r][r] = 1.0;
  return H;
}

auto_aim::observation::Covariance4 identity_R()
{
  auto_aim::observation::Covariance4 R{};
  for (std::size_t i = 0; i < 4; ++i) R[i][i] = 1.0;
  return R;
}

auto_aim::observation::AssociationConfig config_with(double probability)
{
  auto_aim::observation::AssociationConfig c;
  c.nis_upper_probability = probability;
  return c;
}

}  // namespace

int main()
{
  using namespace auto_aim;

  std::printf("1) a zero residual has NIS 0 and is accepted\n");
  {
    const auto H = identity_jacobian();
    const auto P = identity_covariance();
    const auto R = identity_R();
    const observation::Measurement4 r{0, 0, 0, 0};

    const auto stats = observation::evaluate_prior_innovation(r, H, P, R, config_with(0.95));
    check(stats.has_value(), "statistics must be produced when configuration is complete");
    if (stats.has_value()) {
      check_close(stats->nis, 0.0, 1e-12, "NIS of a zero residual is zero");
      check(stats->accepted, "and it is accepted");
      check(stats->dimension == 4, "the dimension is 4");
      check_close(stats->upper_threshold, 9.487729, 1e-6, "the 4-DoF 95% threshold is 9.487729");
      check(
        std::abs(stats->upper_threshold - 0.711) > 1.0,
        "and it is definitely not0.711 (a 1-DoF value)");
    }
  }

  std::printf("2) NIS equals r^T S^-1 r with S = H P H^T + R\n");
  {
    const auto H = identity_jacobian();
    const auto P = identity_covariance();  // P = I
    const auto R = identity_R();           // R = I
    // S = I + I = 2I  =>  NIS = |r|^2 / 2
    const observation::Measurement4 r{1.0, 2.0, 3.0, 4.0};

    const auto stats = observation::evaluate_prior_innovation(r, H, P, R, config_with(0.95));
    check(stats.has_value(), "statistics are produced");
    if (stats.has_value()) {
      const double expected = (1.0 + 4.0 + 9.0 + 16.0) / 2.0;
      check_close(stats->nis, expected, 1e-9, "NIS matches the analytic value 15");
      check(
        !stats->accepted, "and 15 exceeds the 95% threshold, so it is rejected");
 }
  }

  std::printf("3) the residual is preserved verbatim for diagnostics\n");
  {
    const observation::Measurement4 r{0.1, -0.2, 0.3, -0.4};
    const auto stats = observation::evaluate_prior_innovation(
      r, identity_jacobian(), identity_covariance(), identity_R(), config_with(0.95));
    check(stats.has_value(), "statistics are produced");
    if (stats.has_value()) {
      for (std::size_t i = 0; i < 4; ++i) {
        check_close(stats->prior_residual[i], r[i], 1e-15, "residual component " + std::to_string(i));
      }
    }
  }

  std::printf("4) S is reported and is symmetric\n");
  {
    auto P = identity_covariance();
    P[0][0] = 4.0;
    auto R = identity_R();
    R[2][2] = 0.5;

    const auto stats = observation::evaluate_prior_innovation(
      {0, 0, 0, 0}, identity_jacobian(), P, R, config_with(0.95));
    check(stats.has_value(), "statistics are produced");
    if (stats.has_value()) {
      for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
          check_close(
            stats->prior_S[i][j], stats->prior_S[j][i], 1e-15, "S is symmetric");
        }
      }
      check_close(stats->prior_S[0][0], 5.0, 1e-12, "S00 = P00 + R00 = 4 + 1 = 5");
      check_close(stats->prior_S[2][2], 1.5, 1e-12, "S22 = P22 + R22 = 1 + 0.5 = 1.5");
    }
  }

  std::printf("5) tightening the probability tightens the gate\n");
  {
    // 构造一个 NIS 落在 90% 与 95% 之间的关系：|r|^2/2 = 8.5
    const observation::Measurement4 r{std::sqrt(8.5 * 2.0), 0, 0, 0};

    const auto at90 = observation::evaluate_prior_innovation(
      r, identity_jacobian(), identity_covariance(), identity_R(), config_with(0.90));
    const auto at95 = observation::evaluate_prior_innovation(
      r, identity_jacobian(), identity_covariance(), identity_R(), config_with(0.95));

    check(at90.has_value() && at95.has_value(), "both are computed");
    if (at90 && at95) {
      check_close(at90->nis, at95->nis, 1e-12, "the NIS itself does not depend on the threshold");
      check(!at90->accepted, "NIS 8.5 exceeds the 90% threshold 7.779440");
      check(at95->accepted, "but it is inside the 95% threshold 9.487729");
      check(at90->upper_threshold < at95->upper_threshold, "the 90% threshold is the smaller one");
    }
  }

  std::printf("6) no configured probability means no NIS, never a default threshold\n");
  {
    observation::AssociationConfig c;  // nis_upper_probability 未设置
    check(
      !observation::evaluate_prior_innovation(
 {0, 0, 0, 0}, identity_jacobian(), identity_covariance(), identity_R(), c)
         .has_value(),
      "without a configured probability no statistics are invented");
  }

  std::printf("7) impossible probabilities are refused\n");
  {
    for (double bad : {0.0, 1.0, -0.5, 1.5}) {
      check(
        !observation::evaluate_prior_innovation(
           {0, 0, 0, 0}, identity_jacobian(), identity_covariance(), identity_R(), config_with(bad))
           .has_value(),
        "probability " + std::to_string(bad) + " is refused");
    }
  }

  std::printf("8) a non-positive-definite S is refused rather than patched\n");
  {
    auto R = identity_R();
    R[1][1] = -1.0;  // 非正定 R
    check(
      !observation::evaluate_prior_innovation(
         {0, 0, 0, 0}, identity_jacobian(), identity_covariance(), R, config_with(0.95))
         .has_value(),
      "a non-PD S yields no statistics");
  }

  std::printf("9) non-finite inputs are refused\n");
  {
    const observation::Measurement4 r{0.0, std::nan(""), 0.0, 0.0};
    check(
      !observation::evaluate_prior_innovation(
         r, identity_jacobian(), identity_covariance(), identity_R(), config_with(0.95))
         .has_value(),
      "a NaN residual yields no statistics");

    auto P = identity_covariance();
    P[0][0] = std::nan("");
    check(
      !observation::evaluate_prior_innovation(
         {0, 0, 0, 0}, identity_jacobian(), P, identity_R(), config_with(0.95))
         .has_value(),
      "a NaN prior covariance yields no statistics");
  }

  std::printf("10) gating uses the prior, so a rejected measurement leaves P untouched\n");
  {
    // 复制一份 prior，验证 evaluate_prior_innovation 是 const 且无副作用。
    auto P = identity_covariance();
    P[0][0] = 2.0;
    const auto before = P;

    const observation::Measurement4 huge{20.0, 20.0, 20.0, 20.0};
    const auto stats =
      observation::evaluate_prior_innovation(huge, identity_jacobian(), P, identity_R(), config_with(0.95));

    check(stats.has_value() && !stats->accepted, "the huge residual is rejected");
    for (std::size_t i = 0; i < core::state_dimension; ++i) {
      check_close(P[i][i], before[i][i], 0.0, "the prior covariance is untouched");
    }
  }

  std::printf("m05_innovation_gating: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
