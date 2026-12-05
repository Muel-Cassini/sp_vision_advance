// M01 实现：纯运动原语、模型枚举与状态校验。
//
// 契约来源：CONTRACT_DECISIONS v1（M00 发布）
//   D-1  纯 h/H 方程上移为 core:: 自由函数，参数化 (x, id, armor_count)，不传 Target*；
//        正式预测与 ROI 查询共用同一原语，禁止各自实现一份 Q 离散。
//   D-3  查询/候选层不改变 source_frame / state_revision / last_accepted_observation_time。
//
// 数值等价要求（提示词要求 1）：
//   本文件中的 F、Q、前哨站约束、11 维顺序**逐项对照 target.cpp 原实现**移植，
//   不另写近似方程。Target::predict 改为复用本文件，二者由测试证明逐位一致。

#include "estimate.hpp"

#include "psd.hpp"

#include <algorithm>
#include <cmath>

#include "tools/math_tools.hpp"

namespace auto_aim::core
{
namespace
{

// 原 Target::predict 的过程噪声参数（逐项对照 target.cpp）。
struct ProcessNoiseConstants
{
  double translation_acceleration_variance;
  double angular_acceleration_variance;
};

// 原实现：outpost -> v1=10, v2=0.1；其它 -> v1=100, v2=400。
ProcessNoiseConstants default_process_noise(ModelKind kind)
{
  if (kind == ModelKind::outpost) return {10.0, 0.1};
  return {100.0, 400.0};
}

bool is_finite_matrix(const StateCovariance & covariance)
{
  for (const auto & row : covariance)
    for (double value : row)
      if (!std::isfinite(value)) return false;
  return true;
}

bool is_finite_state(const StateVector & values)
{
  for (double value : values)
    if (!std::isfinite(value)) return false;
  return true;
}

// 半正定检查：交给 core/psd.hpp 的唯一实现（特征值判定）。
// 原合法状态可能存在零方差（如全零 P0），因此必须允许奇异；
// 但"正对角 + 负特征值"的不定矩阵不能被当成协方差放行。
bool is_symmetric_positive_semidefinite(const StateCovariance & covariance)
{
  return core::is_positive_semidefinite(covariance, 1e-9);
}

}  // namespace

// ===========================================================================
// KinematicState 具名读取（契约：新代码禁止裸下标）
// ===========================================================================
double KinematicState::component(StateComponent name) const
{
  return values[static_cast<std::size_t>(name)];
}

double KinematicState::yaw_rate_rad_s() const
{
  // 原实现中角速度位于索引 7（见 target.cpp 的 x vx y vy z vz a w r l h 注释）。
  return values[static_cast<std::size_t>(StateComponent::yaw_rate)];
}

double KinematicState::radius_m() const
{
  // 原实现中半径位于索引 8。
  return values[static_cast<std::size_t>(StateComponent::radius)];
}

// ===========================================================================
// 共享纯原语
// ===========================================================================
EstimateResult propagate_estimate(const EstimateSnapshot & source, TimePoint destination)
{
  EstimateResult result;

  // 1. 源状态必须先通过校验：未初始化/非法模型不得被"预测"成看似可用的先验。
  const EstimateFailure validated = validate_estimate(source);
  if (validated != EstimateFailure::none)
  {
    result.reason = validated;
    return result;
  }

  // 2. dt 计算与符号检查。dt<0 明确失败（契约 5：禁止负 dt）。
  const double dt = tools::delta_time(destination, source.state_time);
  if (!std::isfinite(dt))
  {
    result.reason = EstimateFailure::invalid_state;
    return result;
  }
  if (dt < 0.0)
  {
    result.reason = EstimateFailure::negative_dt;
    return result;
  }

  // 3. dt=0：不改变任何数值，也不改变观测年龄/计数（契约 5）。
  //    这里直接返回源快照的副本，而不是走一遍 F=I、Q=0 的乘法，
  //    避免浮点运算引入 -0.0 或极小扰动的可能差异。
  if (dt == 0.0)
  {
    result.estimate = source;
    result.reason = EstimateFailure::none;
    return result;
  }

  // 4. 交给唯一一份纯传播内核（与 Target::predict 同源）。
  const PropagationKernel kernel =
    propagate_raw(source.mean.values, source.covariance, dt, source.model.rules);

  // 5. 组装结果。契约 D-3：纯预测只推进 state_time，
  //    source_frame / state_revision / last_accepted_observation_time / target_generation
  //    全部保持源值——预测不改变来源，也不刷新观测年龄。
  EstimateSnapshot promoted = source;
  promoted.mean.values = kernel.mean;
  promoted.covariance = kernel.covariance;
  promoted.state_time = destination;
  promoted.source_frame = source.source_frame;
  promoted.state_revision = source.state_revision;
  promoted.last_accepted_observation_time = source.last_accepted_observation_time;
  promoted.target_generation = source.target_generation;

  result.estimate = promoted;
  result.reason = EstimateFailure::none;
  return result;
}

PropagationKernel propagate_raw(
  const StateVector & values, const StateCovariance & covariance, double dt,
  const ModelRules & rules)
{
  // 4. 状态转移矩阵 F（逐项对照 target.cpp::predict）。
  std::array<std::array<double, state_dimension>, state_dimension> transition{};
  for (std::size_t i = 0; i < state_dimension; ++i) transition[i][i] = 1.0;
  transition[0][1] = dt;  // center_x <- velocity_x
  transition[2][3] = dt;  // center_y <- velocity_y
  transition[4][5] = dt;  // center_z <- velocity_z
  transition[6][7] = dt;  // yaw      <- yaw_rate

  // 5. 过程噪声 Q（Piecewise White Noise，逐项对照原实现）。
  const ProcessNoiseConstants constants = default_process_noise(rules.kind);
  const double v1 = rules.translation_acceleration_variance.value_or(
    constants.translation_acceleration_variance);
  const double v2 =
    rules.angular_acceleration_variance.value_or(constants.angular_acceleration_variance);

  const double a = dt * dt * dt * dt / 4.0;
  const double b = dt * dt * dt / 2.0;
  const double c = dt * dt;

  StateCovariance process_noise{};
  // 三个平动块各自 2x2：{a*v1, b*v1; b*v1, c*v1}
  const std::size_t translation_blocks[3] = {0, 2, 4};
  for (std::size_t block : translation_blocks)
  {
    process_noise[block][block] = a * v1;
    process_noise[block][block + 1] = b * v1;
    process_noise[block + 1][block] = b * v1;
    process_noise[block + 1][block + 1] = c * v1;
  }
  // yaw/yaw_rate 块：{a*v2, b*v2; b*v2, c*v2}
  process_noise[6][6] = a * v2;
  process_noise[6][7] = b * v2;
  process_noise[7][6] = b * v2;
  process_noise[7][7] = c * v2;
  // r / l / h 三行三列恒为 0（原实现如此）。

  // Match upstream: constrain the input rate BEFORE integrating yaw. Work on
  // a copy so prediction/ROI queries never alter the committed input state.
  StateVector constrained = values;
  const auto rate = static_cast<std::size_t>(StateComponent::yaw_rate);
  if (rules.kind == ModelKind::outpost && rules.converged && std::abs(constrained[rate]) > 2.0)
    constrained[rate] = std::copysign(2.51, constrained[rate]);

  // 6. 状态传播：x_prior = F * x，yaw 限制到 (-pi, pi]。
  StateVector propagated{};
  for (std::size_t i = 0; i < state_dimension; ++i)
  {
    double sum = 0.0;
    for (std::size_t j = 0; j < state_dimension; ++j) sum += transition[i][j] * constrained[j];
    propagated[i] = sum;
  }
  propagated[static_cast<std::size_t>(StateComponent::yaw)] =
    tools::limit_rad(propagated[static_cast<std::size_t>(StateComponent::yaw)]);

  // 8. 协方差传播：P = F P F^T + Q。
  //    用显式三重循环，保持与 Eigen 乘法相同的求和顺序，便于逐位比对。
  StateCovariance fp{};  // F * P
  for (std::size_t i = 0; i < state_dimension; ++i)
    for (std::size_t j = 0; j < state_dimension; ++j)
    {
      double sum = 0.0;
      for (std::size_t k = 0; k < state_dimension; ++k)
        sum += transition[i][k] * covariance[k][j];
      fp[i][j] = sum;
    }

  StateCovariance propagated_covariance{};
  for (std::size_t i = 0; i < state_dimension; ++i)
    for (std::size_t j = 0; j < state_dimension; ++j)
    {
      double sum = 0.0;
      for (std::size_t k = 0; k < state_dimension; ++k) sum += fp[i][k] * transition[j][k];
      propagated_covariance[i][j] = sum + process_noise[i][j];
    }

  PropagationKernel kernel;
  kernel.mean = propagated;
  kernel.covariance = propagated_covariance;
  return kernel;
}

std::vector<ArmorPose> enumerate_model_armors(const EstimateSnapshot & estimate)
{
  std::vector<ArmorPose> armors;

  // 未确认模型不枚举（提示词要求 3：未确认模型拒绝）。
  if (estimate.model.rules.kind == ModelKind::unknown) return armors;

  // 数量必须与模型一致：只接受 2/3/4（提示词要求 3：按实际 armor_count 枚举）。
  const std::size_t count = estimate.model.armor_count;
  if (count != 2 && count != 3 && count != 4) return armors;

  // 与 validate_estimate 保持一致：状态非法时不产出位姿。
  if (!is_finite_state(estimate.mean.values)) return armors;

  const double center_x = estimate.mean.component(StateComponent::center_x);
  const double center_y = estimate.mean.component(StateComponent::center_y);
  const double center_z = estimate.mean.component(StateComponent::center_z);
  const double yaw = estimate.mean.component(StateComponent::yaw);
  const double radius = estimate.mean.component(StateComponent::radius);
  const double radius_difference = estimate.mean.component(StateComponent::radius_difference);
  const double height_difference = estimate.mean.component(StateComponent::height_difference);

  // 不依赖 OpenCV：core 层只用标准库常量，避免把 opencv 头拉进纯数值单元。
  constexpr double kPi = 3.14159265358979323846;
  const double step = 2.0 * kPi / static_cast<double>(count);

  for (std::size_t id = 0; id < count; ++id)
  {
    const double angle = tools::limit_rad(yaw + static_cast<double>(id) * step);

    // 逐项对照 target.cpp::h_armor_xyz：
    //   4 块模型的 id==1||id==3 使用长短轴（r+l、z+h）。
    const bool use_long_short = (count == 4) && (id == 1 || id == 3);
    const double r = use_long_short ? radius + radius_difference : radius;
    const double z = use_long_short ? center_z + height_difference : center_z;

    ArmorPose pose;
    pose.model_index = id;
    pose.center_world_m = {
      center_x - r * std::cos(angle), center_y - r * std::sin(angle), z};
    pose.yaw_rad = angle;
    armors.push_back(pose);
  }

  return armors;
}

EstimateFailure validate_estimate(const EstimateSnapshot & estimate)
{
  // 1. 初始化语义：不能仅凭历史 isinit 字段判定（提示词要求 3），
  //    必须看显式的 Initialization 枚举。
  if (estimate.initialization != Initialization::valid) return EstimateFailure::uninitialized;

  // 2. 数值有限性。
  if (!is_finite_state(estimate.mean.values)) return EstimateFailure::invalid_state;

  // 3. 协方差：有限、对称、对角非负（允许零方差）。
  if (!is_finite_matrix(estimate.covariance)) return EstimateFailure::invalid_covariance;
  if (!is_symmetric_positive_semidefinite(estimate.covariance)) return EstimateFailure::invalid_covariance;

  // 4. 模型：未确认模型无效；armor_count 必须为 2/3/4。
  if (estimate.model.rules.kind == ModelKind::unknown) return EstimateFailure::invalid_model;
  const std::size_t count = estimate.model.armor_count;
  if (count != 2 && count != 3 && count != 4) return EstimateFailure::invalid_model;

  // 5. 半径必须为正且有限：非正半径意味着状态已退化。
  const double radius = estimate.mean.radius_m();
  if (!(radius > 0.0)) return EstimateFailure::invalid_state;
  if (radius + estimate.mean.component(StateComponent::radius_difference) <= 0.0)
    return EstimateFailure::invalid_state;

  return EstimateFailure::none;
}

}  // namespace auto_aim::core
