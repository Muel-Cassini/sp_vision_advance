#ifndef AUTO_AIM__CORE__ESTIMATE_HPP
#define AUTO_AIM__CORE__ESTIMATE_HPP
#include "frame.hpp"

namespace auto_aim::core
{
constexpr std::size_t state_dimension = 11;
using StateVector = std::array<double, state_dimension>;
using StateCovariance = std::array<std::array<double, state_dimension>, state_dimension>;
enum class StateComponent : std::size_t
{
  center_x = 0, velocity_x, center_y, velocity_y, center_z, velocity_z,
  yaw, yaw_rate, radius, radius_difference, height_difference
};
struct KinematicState
{
  StateVector values{};
  // 仅声明：控制/ROI 共用具名读取，避免再混用 [7]/[8]。
  double component(StateComponent name) const;
  double yaw_rate_rad_s() const;
  double radius_m() const;
};
enum class ModelKind { unknown, normal, balance, outpost, base };
enum class Initialization { uninitialized, valid, invalid };
enum class ProcessNoiseModel { upstream_piecewise_acceleration };
struct ModelRules
{
  ModelKind kind = ModelKind::unknown;
  ProcessNoiseModel noise_model = ProcessNoiseModel::upstream_piecewise_acceleration;
  std::optional<double> translation_acceleration_variance, angular_acceleration_variance;
  // 原前哨站速度规则显式输入；查询不调用有副作用的 convergened()。
  bool converged = false;
  std::optional<double> constrained_yaw_rate_magnitude;
  std::string revision;
};
struct ModelDescriptor
{
  ModelRules rules;
  std::size_t armor_count = 0;
  ArmorGeometry geometry;
  std::string geometry_catalog_revision;
  std::string armor_name, armor_type;
};
struct EstimateSnapshot
{
  // 值快照：唯一 x/P，不包含 Target 指针、诊断 deque 或可变别名。
  KinematicState mean;
  StateCovariance covariance{};
  ModelDescriptor model;
  // 最近正式处理帧；纯预测查询不改这个来源键，正式提交时才更新。
  FrameKey source_frame;
  TimePoint state_time{}, last_accepted_observation_time{};
  std::uint64_t target_generation = 0;
  // 每次正式提交递增；纯预测/ROI/Aimer 查询不改变，用于拒绝过期事务。
  std::uint64_t state_revision = 0;
  Initialization initialization = Initialization::uninitialized;
  bool covariance_validated = false;
  std::string tracker_state, calibration_key;
};
enum class EstimateFailure
{
  none, uninitialized, invalid_state, invalid_covariance, invalid_model,
  negative_dt, missing_observation, generation_mismatch, calibration_mismatch,
  geometry_unconfirmed, geometry_mismatch
};
struct EstimateResult
{
  std::optional<EstimateSnapshot> estimate;
  EstimateFailure reason = EstimateFailure::uninitialized;
};
// [M01] 无校验的纯传播内核：全工程唯一一份 F/Q/前哨站方程。
// propagate_estimate（corrected 查询）与 Target::predict（U 原路径）都调用它，
// 因此两条路径的数值必然同源，不存在"另一套近似方程"。
// 调用者负责保证 dt>=0 与源状态合法；本函数不做校验、不触碰任何账本/来源字段。
struct PropagationKernel
{
  StateVector mean{};
  StateCovariance covariance{};
};
PropagationKernel propagate_raw(
  const StateVector & values, const StateCovariance & covariance, double dt,
  const ModelRules & rules);

// G0：正式预测与 ROI 查询共享该纯原语；dt<0 失败，dt=0 不改变观测年龄/计数。
// 保留原 Q 离散语义；状态、协方差、前哨站规则同源，不复制第二套方程。
EstimateResult propagate_estimate(const EstimateSnapshot & source, TimePoint destination);
// 原 Target::armor_xyza_list 也应复用；按模型枚举 2/3/4 块，数量必须验证。
std::vector<ArmorPose> enumerate_model_armors(const EstimateSnapshot & estimate);
// 不依赖从未赋 true 的历史 isinit；检查初始化/有限值/协方差/模型及几何绑定。
// 资产/点序/安装模型版本变化后旧先验失效，不能只沿用相同的类别名称。
EstimateFailure validate_estimate(const EstimateSnapshot & estimate);
}  // namespace auto_aim::core
#endif
