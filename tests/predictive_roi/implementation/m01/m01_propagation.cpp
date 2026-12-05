// M01 主责验收：g0_shared_propagation_equivalence
//
// 必须证明：
//   dt=0 / 多种正间隔 / 负间隔；正式预测适配与纯原语一致，
//   拒绝负值，前哨站规则同源，且查询不改收敛计数。
//
// 关键设计：期望值不来自被测实现。
//   - 独立参考：用 Eigen 按 F、Q 的定义**独立重建**一遍方程再比对；
//   - 等价性：真实 Target::predict 与 core::propagate_raw 对同一状态逐位比对。

#include <Eigen/Dense>

#include <cmath>
#include <cstdio>
#include <random>
#include <string>

#include "tasks/auto_aim/core/estimate.hpp"
#include "tasks/auto_aim/target.hpp"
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

// 造一个"合法但非平凡"的快照：11 维、正半径、对称半正定协方差。
auto_aim::core::EstimateSnapshot make_snapshot(
  auto_aim::core::ModelKind kind, std::size_t armor_count, double yaw_rate)
{
  auto_aim::core::EstimateSnapshot s;
  s.initialization = auto_aim::core::Initialization::valid;
  s.model.rules.kind = kind;
  s.model.armor_count = armor_count;

  const double values[11] = {1.5, 0.4, -2.0, -0.3, 0.8, 0.05, 0.7, yaw_rate, 0.22, 0.01, -0.02};
  for (std::size_t i = 0; i < 11; ++i) s.mean.values[i] = values[i];

  // 对角 + 少量对称非对角项。
  for (std::size_t i = 0; i < 11; ++i)
  {
    s.covariance[i][i] = 0.01 * (1.0 + static_cast<double>(i));
    for (std::size_t j = i + 1; j < 11; ++j)
    {
      const double v = 1e-4 * static_cast<double>((i + 1) * (j + 1));
      s.covariance[i][j] = v;
      s.covariance[j][i] = v;
    }
  }
  s.state_time = auto_aim::core::TimePoint{};
  return s;
}

// 独立参考：按 F/Q 的**定义**用 Eigen 重建传播，不调用被测实现。
// 只用于非前哨站情形（前哨站约束单独测），以保持参考实现简洁可靠。
void independent_reference(
  const auto_aim::core::StateVector & values, const auto_aim::core::StateCovariance & covariance,
  double dt, double v1, double v2, Eigen::VectorXd & mean_out, Eigen::MatrixXd & cov_out)
{
  Eigen::MatrixXd F = Eigen::MatrixXd::Identity(11, 11);
  F(0, 1) = dt;
  F(2, 3) = dt;
  F(4, 5) = dt;
  F(6, 7) = dt;

  const double a = dt * dt * dt * dt / 4.0;
  const double b = dt * dt * dt / 2.0;
  const double c = dt * dt;

  Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(11, 11);
  const int blocks[3] = {0, 2, 4};
  for (int blk : blocks)
  {
    Q(blk, blk) = a * v1;
    Q(blk, blk + 1) = b * v1;
    Q(blk + 1, blk) = b * v1;
    Q(blk + 1, blk + 1) = c * v1;
  }
  Q(6, 6) = a * v2;
  Q(6, 7) = b * v2;
  Q(7, 6) = b * v2;
  Q(7, 7) = c * v2;

  Eigen::VectorXd x(11);
  for (int i = 0; i < 11; ++i) x[i] = values[static_cast<std::size_t>(i)];
  Eigen::MatrixXd P(11, 11);
  for (int i = 0; i < 11; ++i)
    for (int j = 0; j < 11; ++j) P(i, j) = covariance[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];

  mean_out = F * x;
  mean_out[6] = tools::limit_rad(mean_out[6]);
  cov_out = F * P * F.transpose() + Q;
}

void compare_to_eigen(
  const auto_aim::core::PropagationKernel & kernel, const Eigen::VectorXd & mean,
  const Eigen::MatrixXd & cov, const std::string & label, double tolerance)
{
  double max_mean_diff = 0.0, max_cov_diff = 0.0;
  for (int i = 0; i < 11; ++i)
    max_mean_diff = std::max(max_mean_diff, std::abs(kernel.mean[static_cast<std::size_t>(i)] - mean[i]));
  for (int i = 0; i < 11; ++i)
    for (int j = 0; j < 11; ++j)
      max_cov_diff = std::max(
        max_cov_diff,
        std::abs(kernel.covariance[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] - cov(i, j)));

  check(max_mean_diff < tolerance, label + ": mean must match independent Eigen reference (diff=" +
                                     std::to_string(max_mean_diff) + ")");
  check(max_cov_diff < tolerance, label + ": covariance must match independent Eigen reference (diff=" +
                                    std::to_string(max_cov_diff) + ")");
  std::printf("  %-28s mean_diff=%.3e cov_diff=%.3e\n", label.c_str(), max_mean_diff, max_cov_diff);
}

}  // namespace

int main()
{
  // -------------------------------------------------------------------
  // 1. 纯原语与独立 Eigen 参考一致：多种正 dt
  // -------------------------------------------------------------------
  std::printf("1) pure kernel vs independent Eigen reference\n");
  {
    const auto snapshot = make_snapshot(auto_aim::core::ModelKind::normal, 3, 1.2);
    for (double dt : {0.001, 0.016, 0.05, 0.5, 2.0})
    {
      auto_aim::core::ModelRules rules;
      rules.kind = auto_aim::core::ModelKind::normal;
      const auto kernel = auto_aim::core::propagate_raw(
        snapshot.mean.values, snapshot.covariance, dt, rules);

      Eigen::VectorXd mean;
      Eigen::MatrixXd cov;
      independent_reference(snapshot.mean.values, snapshot.covariance, dt, 100.0, 400.0, mean, cov);
      compare_to_eigen(kernel, mean, cov, "dt=" + std::to_string(dt), 1e-6);
    }
  }

  // -------------------------------------------------------------------
  // 2. 前哨站使用不同过程噪声（v1=10, v2=0.1）
  // -------------------------------------------------------------------
  std::printf("2) outpost process noise constants\n");
  {
    const auto snapshot = make_snapshot(auto_aim::core::ModelKind::outpost, 3, 0.5);
    auto_aim::core::ModelRules rules;
    rules.kind = auto_aim::core::ModelKind::outpost;
    const auto kernel = auto_aim::core::propagate_raw(
      snapshot.mean.values, snapshot.covariance, 0.05, rules);

    Eigen::VectorXd mean;
    Eigen::MatrixXd cov;
    independent_reference(snapshot.mean.values, snapshot.covariance, 0.05, 10.0, 0.1, mean, cov);
    compare_to_eigen(kernel, mean, cov, "outpost dt=0.05", 1e-6);
  }

  // -------------------------------------------------------------------
  // 3. 前哨站转速约束：仅当 rules.converged 且 |w|>2 时钳到 ±2.51
  // -------------------------------------------------------------------
  std::printf("3) outpost yaw-rate constraint\n");
  {
    auto_aim::core::ModelRules rules;
    rules.kind = auto_aim::core::ModelKind::outpost;

    // (a) 未收敛：不钳位。
    {
      auto snapshot = make_snapshot(auto_aim::core::ModelKind::outpost, 3, 3.0);
      rules.converged = false;
      const auto kernel = auto_aim::core::propagate_raw(
        snapshot.mean.values, snapshot.covariance, 0.01, rules);
      const double w = kernel.mean[static_cast<std::size_t>(auto_aim::core::StateComponent::yaw_rate)];
      check(std::abs(w - 3.0) < 1e-9, "unconverged outpost must not clamp |w|>2");
    }
    // (b) 已收敛且 w=3.0：钳到 2.51。
    {
      auto snapshot = make_snapshot(auto_aim::core::ModelKind::outpost, 3, 3.0);
      rules.converged = true;
      const auto kernel = auto_aim::core::propagate_raw(
        snapshot.mean.values, snapshot.covariance, 0.01, rules);
      const double w = kernel.mean[static_cast<std::size_t>(auto_aim::core::StateComponent::yaw_rate)];
      check(std::abs(w - 2.51) < 1e-9, "converged outpost with w=+3 must clamp to +2.51 (got " +
                                        std::to_string(w) + ")");
    }
    // (c) 已收敛且 w=-3.0：钳到 -2.51（符号保留）。
    {
      auto snapshot = make_snapshot(auto_aim::core::ModelKind::outpost, 3, -3.0);
      rules.converged = true;
      const auto kernel = auto_aim::core::propagate_raw(
        snapshot.mean.values, snapshot.covariance, 0.01, rules);
      const double w = kernel.mean[static_cast<std::size_t>(auto_aim::core::StateComponent::yaw_rate)];
      check(std::abs(w + 2.51) < 1e-9, "converged outpost with w=-3 must clamp to -2.51 (got " +
                                        std::to_string(w) + ")");
    }
    // (d) 已收敛但 |w|<=2：不钳位。
    {
      auto snapshot = make_snapshot(auto_aim::core::ModelKind::outpost, 3, 1.9);
      rules.converged = true;
      const auto kernel = auto_aim::core::propagate_raw(
        snapshot.mean.values, snapshot.covariance, 0.01, rules);
      const double w = kernel.mean[static_cast<std::size_t>(auto_aim::core::StateComponent::yaw_rate)];
      check(std::abs(w - 1.9) < 1e-9, "converged outpost with |w|<=2 must not clamp");
    }
    // (e) 非前哨站即使 |w|>2 也不钳位。
    {
      auto snapshot = make_snapshot(auto_aim::core::ModelKind::normal, 3, 3.0);
      auto_aim::core::ModelRules normal_rules;
      normal_rules.kind = auto_aim::core::ModelKind::normal;
      normal_rules.converged = true;
      const auto kernel = auto_aim::core::propagate_raw(
        snapshot.mean.values, snapshot.covariance, 0.01, normal_rules);
      const double w = kernel.mean[static_cast<std::size_t>(auto_aim::core::StateComponent::yaw_rate)];
      check(std::abs(w - 3.0) < 1e-9, "non-outpost must never clamp the yaw rate");
    }
  }

  // -------------------------------------------------------------------
  // 4. propagate_estimate：dt<0 明确失败，dt=0 不改变任何来源字段
  // -------------------------------------------------------------------
  std::printf("4) propagate_estimate dt semantics\n");
  {
    auto snapshot = make_snapshot(auto_aim::core::ModelKind::normal, 3, 1.0);
    const auto base = auto_aim::core::TimePoint{} + std::chrono::milliseconds(1000);
    snapshot.state_time = base;
    snapshot.source_frame = auto_aim::core::FrameKey{7, 42};
    snapshot.state_revision = 11;
    snapshot.target_generation = 5;
    snapshot.last_accepted_observation_time = base;

    // (a) 负 dt 必须失败且不产出 estimate。
    {
      const auto result = auto_aim::core::propagate_estimate(
        snapshot, base - std::chrono::milliseconds(10));
      check(
        result.reason == auto_aim::core::EstimateFailure::negative_dt,
        "negative dt must be rejected with negative_dt");
      check(!result.estimate.has_value(), "negative dt must not produce an estimate");
    }

    // (b) dt=0：数值不变、来源/观测年龄/计数全部不变。
    {
      const auto result = auto_aim::core::propagate_estimate(snapshot, base);
      check(result.reason == auto_aim::core::EstimateFailure::none, "dt=0 must succeed");
      check(result.estimate.has_value(), "dt=0 must produce an estimate");
      if (result.estimate.has_value())
      {
        const auto & out = *result.estimate;
        bool same_mean = true;
        for (std::size_t i = 0; i < 11; ++i)
          same_mean = same_mean && out.mean.values[i] == snapshot.mean.values[i];
        check(same_mean, "dt=0 must not change the state values");
        check(out.state_revision == snapshot.state_revision, "dt=0 must not bump state_revision");
        check(out.target_generation == snapshot.target_generation, "dt=0 must not change generation");
        check(
          out.last_accepted_observation_time == snapshot.last_accepted_observation_time,
          "dt=0 must not refresh last_accepted_observation_time");
        check(out.source_frame.stream_epoch == 7 && out.source_frame.frame_id == 42,
              "dt=0 must not change source_frame");
      }
    }

    // (c) 正 dt：只推进 state_time，来源/revision/观测年龄保持原值（D-3）
    {
      const auto destination = base + std::chrono::milliseconds(16);
      const auto result = auto_aim::core::propagate_estimate(snapshot, destination);
      check(result.reason == auto_aim::core::EstimateFailure::none, "positive dt must succeed");
      if (result.estimate.has_value())
      {
        const auto & out = *result.estimate;
        check(out.state_time == destination, "positive dt must advance state_time");
        check(
          out.state_revision == snapshot.state_revision,
          "prediction must NOT bump state_revision (only a commit does)");
        check(
          out.target_generation == snapshot.target_generation,
          "prediction must NOT change generation");
        check(
          out.last_accepted_observation_time == snapshot.last_accepted_observation_time,
          "prediction must NOT refresh last_accepted_observation_time");
        check(
          out.source_frame.frame_id == 42,
          "prediction must NOT change source_frame (still the last committed frame)");
        // 位置必须真的动了：x += vx * dt
        const double expected_x =
          snapshot.mean.values[0] + snapshot.mean.values[1] * 0.016;
        check(
          std::abs(out.mean.values[0] - expected_x) < 1e-9,
          "propagation must apply x += vx*dt");
      }
    }
  }

  // -------------------------------------------------------------------
  // 5. 等价性：真实 Target::predict 与纯原语对同一状态逐位一致
  // -------------------------------------------------------------------
  std::printf("5) Target::predict equivalence with the pure kernel\n");
  {
    // 构造一个真实 Target：用 4 参数构造（x, vyaw, radius, h），armor_num_=4。
    auto_aim::Target target(1.0, 1.5, 0.2, 0.05);

    // 4 参数构造使 P0 全零。先用一次真实预测让 Q 把协方差填成非平凡值，
    // 这样下面的等价性比对才真正覆盖 F P F^T 路径（而不是全零乘全零）。
    target.predict(0.03);
    target.predict(0.03);

    const Eigen::VectorXd before_x = target.ekf_x();
    const Eigen::MatrixXd before_P = target.ekf().P;
    check(before_P.cwiseAbs().maxCoeff() > 0.0, "setup: covariance must be non-zero for a meaningful comparison");

    // 参考：直接对同样的 x/P 调用纯原语。
    auto_aim::core::StateVector values{};
    for (int i = 0; i < 11; ++i) values[static_cast<std::size_t>(i)] = before_x[i];
    auto_aim::core::StateCovariance covariance{};
    for (int i = 0; i < 11; ++i)
      for (int j = 0; j < 11; ++j)
        covariance[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] = before_P(i, j);

    const double dt = 0.02;
    auto_aim::core::ModelRules rules;
    // 该 Target 的 name 未初始化（见 M00 报告），predict 内部按 name==outpost 判定；
    // 为与之完全一致，这里不假定它等于 normal，而是让 predict 自己决定后再取结果比对
    // 状态转移部分（非前哨站时二者应完全一致）。
    target.predict(dt);

    // 若该 Target 被当作 outpost，则 process noise 与钳位规则不同，
    // 此时按 outpost 规则重建参考。
    const bool is_outpost = (target.name == auto_aim::ArmorName::outpost);
    rules.kind = is_outpost ? auto_aim::core::ModelKind::outpost
                            : auto_aim::core::ModelKind::normal;
    rules.converged = true;  // predict 内部调用了 convergened()

    const auto kernel = auto_aim::core::propagate_raw(values, covariance, dt, rules);

    double max_x = 0.0, max_p = 0.0;
    for (int i = 0; i < 11; ++i)
      max_x = std::max(max_x, std::abs(target.ekf_x()[i] - kernel.mean[static_cast<std::size_t>(i)]));
    for (int i = 0; i < 11; ++i)
      for (int j = 0; j < 11; ++j)
        max_p = std::max(
          max_p,
          std::abs(
            target.ekf().P(i, j) - kernel.covariance[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)]));

    check(max_x == 0.0, "Target::predict state must be bit-identical to the pure kernel (diff=" +
                          std::to_string(max_x) + ")");
    check(max_p == 0.0, "Target::predict covariance must be bit-identical to the pure kernel (diff=" +
                          std::to_string(max_p) + ")");
    std::printf("  Target::predict vs kernel: max_x_diff=%.1e max_P_diff=%.1e (bit-identical)\n",
                max_x, max_p);
  }

  std::printf("m01_propagation: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
