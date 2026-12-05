#include "target.hpp"

#include <numeric>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{
// 将 ARMOR_NAMES 中的字符串键转回枚举；未知键返回 not_armor。
// 用于把 corrected_model_ 的只读描述还原成 Target 的展示字段，
// 不作为任何几何/类别判定依据。
ArmorName armor_name_from_key(const std::string & key)
{
  for (std::size_t i = 0; i < ARMOR_NAMES.size(); ++i) {
    if (ARMOR_NAMES[i] == key) return static_cast<ArmorName>(i);
  }
  return ArmorName::not_armor;
}
}  // namespace


Target::Target(
  const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
  Eigen::VectorXd P0_dig)
: name(armor.name),
  armor_type(armor.type),
  jumped(false),
  last_id(0),
  update_count_(0),
  armor_num_(armor_num),
  t_(t),
  is_switch_(false),
  is_converged_(false),
  switch_count_(0)
{
  auto r = radius;
  priority = armor.priority;
  const Eigen::VectorXd & xyz = armor.xyz_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;

  // 旋转中心的坐标
  auto center_x = xyz[0] + r * std::cos(ypr[0]);
  auto center_y = xyz[1] + r * std::sin(ypr[0]);
  auto center_z = xyz[2];

  // x vx y vy z vz a w r l h
  // a: angle
  // w: angular velocity
  // l: r2 - r1
  // h: z2 - z1
  Eigen::VectorXd x0{{center_x, 0, center_y, 0, center_z, 0, ypr[0], 0, r, 0, 0}};  //初始化预测量
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[6] = tools::limit_rad(c[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
}

Target::Target(double x, double vyaw, double radius, double h) : armor_num_(4)
{
  Eigen::VectorXd x0{{x, 0, 0, 0, 0, 0, 0, vyaw, radius, 0, h}};
  Eigen::VectorXd P0_dig{{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[6] = tools::limit_rad(c[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
}

void Target::predict(std::chrono::steady_clock::time_point t)
{
  auto dt = tools::delta_time(t, t_);
  predict(dt);
  t_ = t;
}

void Target::predict(double dt)
{
  // [M01] U 原路径改为复用 core::propagate_raw —— 全工程唯一一份 F/Q/前哨站方程。
  // 语义逐项保持与原实现一致：
  //   - Q 的 Piecewise White Noise 参数（outpost v1=10/v2=0.1，其它 v1=100/v2=400）；
  //   - 前哨站转速约束 |w|>2 -> ±2.51，且仅在 convergened() 为真时生效；
  //   - yaw 在传播后 limit_rad；
  //   - P = F P F^T + Q。
  // 与原实现的唯一差异是求和顺序来自显式循环而非 Eigen 乘法，
  // 由 m01_shared_propagation_equivalence 证明二者数值一致。

  // 原实现在 dt<0 时不做检查（U 行为保持）；这里同样不引入新的拒绝路径。
  core::ModelRules rules;
  if (corrected_model_) {
    rules = corrected_model_->rules;
    rules.converged = convergence_ready();
  } else {
    rules.kind = (name == ArmorName::outpost) ? core::ModelKind::outpost : core::ModelKind::normal;
    rules.converged = this->convergened(); // retain legacy mutation timing
  }

  core::StateVector values{};
  for (int i = 0; i < 11; ++i) values[static_cast<std::size_t>(i)] = ekf_.x[i];

  core::StateCovariance covariance{};
  for (int i = 0; i < 11; ++i)
    for (int j = 0; j < 11; ++j) covariance[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] = ekf_.P(i, j);

  const core::PropagationKernel kernel = core::propagate_raw(values, covariance, dt, rules);

  for (int i = 0; i < 11; ++i) ekf_.x[i] = kernel.mean[static_cast<std::size_t>(i)];
  for (int i = 0; i < 11; ++i)
    for (int j = 0; j < 11; ++j)
      ekf_.P(i, j) = kernel.covariance[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];
}

void Target::update(const Armor & armor)
{
  // 装甲板匹配
  int id;
  auto min_angle_error = 1e10;
  const std::vector<Eigen::Vector4d> & xyza_list = armor_xyza_list();

  std::vector<std::pair<Eigen::Vector4d, int>> xyza_i_list;
  for (int i = 0; i < armor_num_; i++) {
    xyza_i_list.push_back({xyza_list[i], i});
  }

  std::sort(
    xyza_i_list.begin(), xyza_i_list.end(),
    [](const std::pair<Eigen::Vector4d, int> & a, const std::pair<Eigen::Vector4d, int> & b) {
      Eigen::Vector3d ypd1 = tools::xyz2ypd(a.first.head(3));
      Eigen::Vector3d ypd2 = tools::xyz2ypd(b.first.head(3));
      return ypd1[2] < ypd2[2];
    });

  // 取前3个distance最小的装甲板
  for (int i = 0; i < 3; i++) {
    const auto & xyza = xyza_i_list[i].first;
    Eigen::Vector3d ypd = tools::xyz2ypd(xyza.head(3));
    auto angle_error = std::abs(tools::limit_rad(armor.ypr_in_world[0] - xyza[3])) +
                       std::abs(tools::limit_rad(armor.ypd_in_world[0] - ypd[0]));

    if (std::abs(angle_error) < std::abs(min_angle_error)) {
      id = xyza_i_list[i].second;
      min_angle_error = angle_error;
    }
  }

  if (id != 0) jumped = true;

  if (id != last_id) {
    is_switch_ = true;
  } else {
    is_switch_ = false;
  }

  if (is_switch_) switch_count_++;

  last_id = id;
  update_count_++;

  update_ypda(armor, id);
}

void Target::update_ypda(const Armor & armor, int id)
{
  //观测jacobi
  Eigen::MatrixXd H = h_jacobian(ekf_.x, id);
  // 原几何 R 只能有一份实现：观测层/关联/后验与这里的旧更新路径共用
  // observation::legacy_geometry_R。世界系方位角仍由 Solver 写入
  // measurement[0]（ypd_in_world[0] 即 atan2(world.y, world.x)），
  // 不能另写一份相机系公式导致 U/C/R 漂移。
  observation::PoseHypothesis legacy_pose;
  legacy_pose.measurement = {
    armor.ypd_in_world[0], armor.ypd_in_world[1], armor.ypd_in_world[2],
    armor.ypr_in_world[0]};
  const observation::Covariance4 legacy_R =
    observation::legacy_geometry_R(legacy_pose);

  Eigen::MatrixXd R(4, 4);
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) R(i, j) = legacy_R[i][j];

  // 定义非线性转换函数h: x -> z
  auto h = [&](const Eigen::VectorXd & x) -> Eigen::Vector4d {
    Eigen::VectorXd xyz = h_armor_xyz(x, id);
    Eigen::VectorXd ypd = tools::xyz2ypd(xyz);
    auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
    return {ypd[0], ypd[1], ypd[2], angle};
  };

  // 防止夹角求差出现异常值
  auto z_subtract = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a - b;
    c[0] = tools::limit_rad(c[0]);
    c[1] = tools::limit_rad(c[1]);
    c[3] = tools::limit_rad(c[3]);
    return c;
  };

  const Eigen::VectorXd & ypd = armor.ypd_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;
  Eigen::VectorXd z{{ypd[0], ypd[1], ypd[2], ypr[0]}};  //获得观测量

  ekf_.update(z, H, R, h, z_subtract);
}

Eigen::VectorXd Target::ekf_x() const { return ekf_.x; }

const tools::ExtendedKalmanFilter & Target::ekf() const { return ekf_; }

std::vector<Eigen::Vector4d> Target::armor_xyza_list() const
{
  std::vector<Eigen::Vector4d> _armor_xyza_list;

  for (int i = 0; i < armor_num_; i++) {
    auto angle = tools::limit_rad(ekf_.x[6] + i * 2 * CV_PI / armor_num_);
    Eigen::Vector3d xyz = h_armor_xyz(ekf_.x, i);
    _armor_xyza_list.push_back({xyz[0], xyz[1], xyz[2], angle});
  }
  return _armor_xyza_list;
}

bool Target::diverged() const
{
  auto r_ok = ekf_.x[8] > 0.05 && ekf_.x[8] < 0.5;
  auto l_ok = ekf_.x[8] + ekf_.x[9] > 0.05 && ekf_.x[8] + ekf_.x[9] < 0.5;

  if (r_ok && l_ok) return false;

  tools::logger()->debug("[Target] r={:.3f}, l={:.3f}", ekf_.x[8], ekf_.x[9]);
  return true;
}

bool Target::convergence_ready() const
{
  const int threshold = name == ArmorName::outpost ? 10 : 3;
  return is_converged_ || (update_count_ > threshold && !diverged());
}

bool Target::convergened()
{
  is_converged_ = convergence_ready();
  return is_converged_;
}

// 计算出装甲板中心的坐标（考虑长短轴）
Eigen::Vector3d Target::h_armor_xyz(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  auto r = (use_l_h) ? x[8] + x[9] : x[8];
  auto armor_x = x[0] - r * std::cos(angle);
  auto armor_y = x[2] - r * std::sin(angle);
  auto armor_z = (use_l_h) ? x[4] + x[10] : x[4];

  return {armor_x, armor_y, armor_z};
}

Eigen::MatrixXd Target::h_jacobian(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  auto r = (use_l_h) ? x[8] + x[9] : x[8];
  auto dx_da = r * std::sin(angle);
  auto dy_da = -r * std::cos(angle);

  auto dx_dr = -std::cos(angle);
  auto dy_dr = -std::sin(angle);
  auto dx_dl = (use_l_h) ? -std::cos(angle) : 0.0;
  auto dy_dl = (use_l_h) ? -std::sin(angle) : 0.0;

  auto dz_dh = (use_l_h) ? 1.0 : 0.0;

  // clang-format off
  Eigen::MatrixXd H_armor_xyza{
    {1, 0, 0, 0, 0, 0, dx_da, 0, dx_dr, dx_dl,     0},
    {0, 0, 1, 0, 0, 0, dy_da, 0, dy_dr, dy_dl,     0},
    {0, 0, 0, 0, 1, 0,     0, 0,     0,     0, dz_dh},
    {0, 0, 0, 0, 0, 0,     1, 0,     0,     0,     0}
  };
  // clang-format on

  Eigen::VectorXd armor_xyz = h_armor_xyz(x, id);
  Eigen::MatrixXd H_armor_ypd = tools::xyz2ypd_jacobian(armor_xyz);
  // clang-format off
  Eigen::MatrixXd H_armor_ypda{
    {H_armor_ypd(0, 0), H_armor_ypd(0, 1), H_armor_ypd(0, 2), 0},
    {H_armor_ypd(1, 0), H_armor_ypd(1, 1), H_armor_ypd(1, 2), 0},
    {H_armor_ypd(2, 0), H_armor_ypd(2, 1), H_armor_ypd(2, 2), 0},
    {                0,                 0,                 0, 1}
  };
  // clang-format on

  return H_armor_ypda * H_armor_xyza;
}

// ===========================================================================
// [M01] 值快照导出与账本读取
// ===========================================================================
std::optional<core::KinematicState> Target::motion_state() const
{
  if (ekf_.x.size() != static_cast<int>(core::state_dimension)) return std::nullopt;
  core::KinematicState state;
  for (std::size_t i=0; i<core::state_dimension; ++i) {
    if (!std::isfinite(ekf_.x[i])) return std::nullopt;
    state.values[i] = ekf_.x[i];
  }
  return state;
}

core::EstimateResult Target::kinematic_snapshot() const
{
  core::EstimateResult result;

  // 快照必须来自**实际存在**的正式状态：没有 11 维状态就不导出，
  // 不用 isinit 字段猜测。ekf_.x 尺寸为 0 表示从未初始化。
  if (ekf_.x.size() != static_cast<int>(core::state_dimension)) {
    result.reason = core::EstimateFailure::uninitialized;
    return result;
  }

  core::EstimateSnapshot snapshot;

  // 1. 唯一的 x 值拷贝（不共享 EKF 内部缓冲）。
  for (std::size_t i = 0; i < core::state_dimension; ++i)
    snapshot.mean.values[i] = ekf_.x[static_cast<int>(i)];
  for (std::size_t i = 0; i < core::state_dimension; ++i)
    for (std::size_t j = 0; j < core::state_dimension; ++j)
      snapshot.covariance[i][j] = ekf_.P(static_cast<int>(i), static_cast<int>(j));

  // 2. 元数据来自产生正式状态的账本，不从当前配置猜（提示词要求 4）。
  snapshot.source_frame = corrected_ledger_.cursor.last_committed_frame.value_or(core::FrameKey{});
  snapshot.state_time = t_;
  snapshot.last_accepted_observation_time =
    corrected_ledger_.last_accepted_observation_time.value_or(core::TimePoint{});
  snapshot.target_generation = corrected_ledger_.cursor.target_generation;
  snapshot.state_revision = corrected_ledger_.cursor.state_revision;
  snapshot.calibration_key = corrected_ledger_.calibration_key;
  snapshot.initialization = initialization_;

  // 3. 模型描述来自生成正式状态的 corrected_model_；
  //    若尚未建立（例如沿用了原构造路径），则按 name/armor_num_ 导出**只读**描述，
  //    并明确标记 rules.kind，绝不声明为 confirmed 的几何。
  if (corrected_model_.has_value()) {
    snapshot.model = *corrected_model_;
    snapshot.model.rules.converged = convergence_ready();
  } else {
    snapshot.model.armor_count = static_cast<std::size_t>(armor_num_);
    snapshot.model.rules.kind =
      (name == ArmorName::outpost) ? core::ModelKind::outpost : core::ModelKind::normal;
    snapshot.model.armor_name = ARMOR_NAMES[static_cast<std::size_t>(name)];
  }

  result.reason = core::validate_estimate(snapshot);
  if (result.reason == core::EstimateFailure::none) result.estimate = snapshot;
  return result;
}

int Target::armor_count() const { return armor_num_; }

core::CommitCursor Target::commit_cursor() const { return corrected_ledger_.cursor; }

bool Target::checkinit() { return isinit; }


// ===========================================================================
// [M01] corrected 正式提交：初始化与重置
// 真正的写入必须"先构造完整下一状态，再原子替换"，失败不得部分写回（D-4）。
// commit_associated_frame（测量更新）依赖 M05 的 apply_accepted_observations，
// 单独放在 target_transactions.cpp。
// ===========================================================================
core::CommitReceipt Target::commit_initial_estimate(
  const observation::InitializationCandidate & candidate)
{
  core::CommitReceipt receipt;
  receipt.key = candidate.transaction.key;
  receipt.kind = core::CommitKind::initialization;

  // 1. 先校验上下文与候选；任何失败都直接返回，不触碰任何成员。
  const core::CommitFailure failure = core::validate_commit_candidate(
    corrected_ledger_, candidate.transaction, candidate.estimate);
  if (failure != core::CommitFailure::none) {
    receipt.failure = failure;
    receipt.state_written = false;
    receipt.resulting_cursor = corrected_ledger_.cursor;
    return receipt;
  }

  // 2. 初始化消费的观测必须恰好一次且非空（契约 9）。
  if (candidate.consumed_observation_ids.empty()) {
    receipt.failure = core::CommitFailure::invalid_candidate;
    receipt.state_written = false;
    receipt.resulting_cursor = corrected_ledger_.cursor;
    return receipt;
  }

  // 3. 在局部副本上完成全部计算，确认无误后再一次性替换。
  const core::EstimateSnapshot & estimate = candidate.estimate;

  // 新代次：初始化开启新目标身份（D-3 层 B）。
  core::CommitCursor next_cursor;
  next_cursor.target_generation = corrected_ledger_.cursor.target_generation + 1;
  next_cursor.state_revision = corrected_ledger_.cursor.state_revision + 1;
  next_cursor.last_committed_frame = candidate.transaction.key;

  // 4. 原子替换。
  // 注意：默认构造的 Target 里 ekf_.x / ekf_.P 是**空**向量/矩阵
  // （ExtendedKalmanFilter() = default）。必须先按 11 维建立存储，
  // 否则下面的下标写入是越界访问（曾导致 segfault）。
  Eigen::VectorXd next_x(static_cast<int>(core::state_dimension));
  Eigen::MatrixXd next_P(
    static_cast<int>(core::state_dimension), static_cast<int>(core::state_dimension));
  for (std::size_t i = 0; i < core::state_dimension; ++i)
    next_x[static_cast<int>(i)] = estimate.mean.values[i];
  for (std::size_t i = 0; i < core::state_dimension; ++i)
    for (std::size_t j = 0; j < core::state_dimension; ++j)
      next_P(static_cast<int>(i), static_cast<int>(j)) = estimate.covariance[i][j];

  ekf_.x = next_x;
  ekf_.P = next_P;

  corrected_model_ = estimate.model;
  // New identity owns new convergence/switch history. Clear these only after
  // the entire initialization candidate has passed validation.
  is_converged_ = false;
  corrected_model_->rules.converged = false;
  is_switch_ = false;
  switch_count_ = 0;
  update_count_ = 0;
  last_id = 0;
  jumped = false;
  t_ = candidate.transaction.image_time;
  initialization_ = core::Initialization::valid;
  name = armor_name_from_key(corrected_model_->armor_name);
  armor_type = corrected_model_->armor_type == "big" ? ArmorType::big : ArmorType::small;
  armor_num_ = static_cast<int>(corrected_model_->armor_count);
  isinit = true;

  corrected_ledger_.cursor = next_cursor;
  corrected_ledger_.last_accepted_observation_time = candidate.transaction.image_time;
  if (!candidate.transaction.calibration_key.empty())
    corrected_ledger_.calibration_key = candidate.transaction.calibration_key;

  receipt.state_written = true;
  receipt.failure = core::CommitFailure::none;
  receipt.resulting_cursor = next_cursor;
  receipt.consumed_observation_ids = candidate.consumed_observation_ids;
  receipt.last_accepted_observation_time = candidate.transaction.image_time;
  return receipt;
}

core::CommitReceipt Target::reset_corrected_estimate(
  const core::FrameCommitContext & transaction)
{
  core::CommitReceipt receipt;
  receipt.key = transaction.key;

  core::FrameCommitContext context = transaction;
  context.kind = core::CommitKind::reset;

  const core::CommitFailure failure = core::validate_commit_context(corrected_ledger_, context);
  if (failure != core::CommitFailure::none) {
    receipt.kind = core::CommitKind::reset;
    receipt.failure = failure;
    receipt.state_written = false;
    receipt.resulting_cursor = corrected_ledger_.cursor;
    return receipt;
  }

  // 重置：清空状态并把代次推进到新一代（旧 prior 立即失效）。
  core::CommitCursor next_cursor;
  next_cursor.target_generation = corrected_ledger_.cursor.target_generation + 1;
  next_cursor.state_revision = corrected_ledger_.cursor.state_revision + 1;
  next_cursor.last_committed_frame = transaction.key;

  ekf_.x = Eigen::VectorXd{};
  ekf_.P = Eigen::MatrixXd{};
  corrected_model_.reset();
  initialization_ = core::Initialization::uninitialized;
  isinit = false;
  is_converged_ = false;
  is_switch_ = false;
  switch_count_ = 0;
  update_count_ = 0;
  last_id = 0;
  jumped = false;
  t_ = transaction.image_time;

  corrected_ledger_.cursor = next_cursor;
  // The reset was validated against the old asset; an empty state owns no
  // calibration. The next initialization binds its new asset atomically.
  corrected_ledger_.calibration_key.clear();
  corrected_ledger_.last_accepted_observation_time.reset();

  receipt.kind = core::CommitKind::reset;
  receipt.state_written = true;
  receipt.failure = core::CommitFailure::none;
  receipt.resulting_cursor = next_cursor;
  return receipt;
}

}  // namespace auto_aim
