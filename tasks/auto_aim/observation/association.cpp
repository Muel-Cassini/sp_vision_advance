#include "association.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>

#include "quality.hpp"
#include "tasks/auto_aim/core/psd.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim::observation
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

bool finite(double v) { return std::isfinite(v); }

// ---- 纯 h/H 方程（D-1）----
//
// 与 Target::h_armor_xyz / Target::h_jacobian 同一数学定义，但不接收 Target*，
// 只接收状态向量与标量参数。这样正式更新、整帧关联、ROI 预测可共用一份实现，
// 不会出现"关联用一套、更新用另一套"的漂移。
Eigen::Vector3d armor_xyz(
  const core::StateVector & x, std::size_t id, std::size_t armor_count)
{
  const double yaw = x[static_cast<std::size_t>(core::StateComponent::yaw)];
  const double r0 = x[static_cast<std::size_t>(core::StateComponent::radius)];
  const double rl = x[static_cast<std::size_t>(core::StateComponent::radius_difference)];
  const double z0 = x[static_cast<std::size_t>(core::StateComponent::center_z)];
  const double zh = x[static_cast<std::size_t>(core::StateComponent::height_difference)];

  const double angle = tools::limit_rad(
    yaw + static_cast<double>(id) * 2.0 * kPi / static_cast<double>(armor_count));
  // 4 块模型的 1/3 号装甲使用长短轴（与 Target 实现一致）。
  const bool use_long_short = (armor_count == 4) && (id == 1 || id == 3);
  const double r = use_long_short ? r0 + rl : r0;
  const double z = use_long_short ? z0 + zh : z0;

  return {
    x[static_cast<std::size_t>(core::StateComponent::center_x)] - r * std::cos(angle),
    x[static_cast<std::size_t>(core::StateComponent::center_y)] - r * std::sin(angle), z};
}

// 测量 h(x, id) = (yaw, pitch, distance, armor_yaw)。
Measurement4 observe(
  const core::StateVector & x, std::size_t id, std::size_t armor_count)
{
  const Eigen::Vector3d xyz = armor_xyz(x, id, armor_count);
  const Eigen::Vector3d ypd = tools::xyz2ypd(xyz);
  const double yaw = x[static_cast<std::size_t>(core::StateComponent::yaw)];
  const double armor_yaw =
    tools::limit_rad(yaw + static_cast<double>(id) * 2.0 * kPi / static_cast<double>(armor_count));
  return {ypd[0], ypd[1], ypd[2], armor_yaw};
}

MeasurementJacobian jacobian(
  const core::StateVector & x, std::size_t id, std::size_t armor_count)
{
  const double yaw = x[static_cast<std::size_t>(core::StateComponent::yaw)];
  const double r0 = x[static_cast<std::size_t>(core::StateComponent::radius)];
  const double rl = x[static_cast<std::size_t>(core::StateComponent::radius_difference)];

  const double angle = tools::limit_rad(
    yaw + static_cast<double>(id) * 2.0 * kPi / static_cast<double>(armor_count));
  const bool use_long_short = (armor_count == 4) && (id == 1 || id == 3);
  const double r = use_long_short ? r0 + rl : r0;

  const double dx_da = r * std::sin(angle);
  const double dy_da = -r * std::cos(angle);
  const double dx_dr = -std::cos(angle);
  const double dy_dr = -std::sin(angle);
  const double dx_dl = use_long_short ? -std::cos(angle) : 0.0;
  const double dy_dl = use_long_short ? -std::sin(angle) : 0.0;
  const double dz_dh = use_long_short ? 1.0 : 0.0;

  // H_armor_xyza：状态 → 装甲位置的 3x11 雅可比（只用到 xyz 三行）。
  Eigen::MatrixXd H_xyza(4, static_cast<int>(core::state_dimension));
  H_xyza.setZero();
  H_xyza(0, static_cast<int>(core::StateComponent::center_x)) = 1;
  H_xyza(0, static_cast<int>(core::StateComponent::yaw)) = dx_da;
  H_xyza(0, static_cast<int>(core::StateComponent::radius)) = dx_dr;
  H_xyza(0, static_cast<int>(core::StateComponent::radius_difference)) = dx_dl;
  H_xyza(1, static_cast<int>(core::StateComponent::center_y)) = 1;
  H_xyza(1, static_cast<int>(core::StateComponent::yaw)) = dy_da;
  H_xyza(1, static_cast<int>(core::StateComponent::radius)) = dy_dr;
  H_xyza(1, static_cast<int>(core::StateComponent::radius_difference)) = dy_dl;
  H_xyza(2, static_cast<int>(core::StateComponent::center_z)) = 1;
  H_xyza(2, static_cast<int>(core::StateComponent::height_difference)) = dz_dh;
  H_xyza(3, static_cast<int>(core::StateComponent::yaw)) = 1;

  const Eigen::Vector3d xyz = armor_xyz(x, id, armor_count);
  const Eigen::MatrixXd H_ypd = tools::xyz2ypd_jacobian(xyz);

  Eigen::MatrixXd H_ypda(4, 4);
  H_ypda.setZero();
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) H_ypda(i, j) = H_ypd(i, j);
  }
  H_ypda(3, 3) = 1;

  const Eigen::MatrixXd H = H_ypda * H_xyza;

  MeasurementJacobian out{};
  for (std::size_t r = 0; r < 4; ++r)
    for (std::size_t c = 0; c < core::state_dimension; ++c) out[r][c] = H(static_cast<int>(r), static_cast<int>(c));
  return out;
}

// 角度分量环绕；其余分量直接相减。
Measurement4 angle_wrapped_difference(const Measurement4 & a, const Measurement4 & b)
{
  Measurement4 d{};
  for (std::size_t i = 0; i < 4; ++i) d[i] = a[i] - b[i];
  d[0] = tools::limit_rad(d[0]);
  d[1] = tools::limit_rad(d[1]);
  d[3] = tools::limit_rad(d[3]);
  return d;
}

// 4 维上分位阈值。维数固定为 4 时 95% ≈ 9.487729。
double chi2_upper_threshold(double probability, std::size_t dimension)
{
  if (dimension != 4) return std::numeric_limits<double>::quiet_NaN();
  if (!std::isfinite(probability) || probability <= 0 || probability >= 1)
    return std::numeric_limits<double>::quiet_NaN();
  // df=4 survival function is exp(-x/2)*(1+x/2). Invert its log
  // monotonically, avoiding cancellation near p=0 and underflow near p=1.
  const double log_survival = std::log1p(-probability);
  double low = 0, high = 1;
  const auto survival = [](double x) { return std::log1p(x/2) - x/2; };
  while (survival(high) > log_survival) high *= 2;
  for (int i=0; i<100; ++i) {
    const double mid = (low+high)/2;
    if (survival(mid) > log_survival) low = mid;
    else high = mid;
  }
  return (low+high)/2;
}

// 3x3 / 4x4 对称正定求逆（Cholesky），避免显式 general inverse。
bool spd_inverse4(const Covariance4 & in, Covariance4 & out)
{
  Eigen::Matrix4d m;
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) m(i, j) = in[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];

  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) {
      if (!finite(m(i, j))) return false;
    }

  Eigen::LLT<Eigen::Matrix4d> llt(m);
  if (llt.info() != Eigen::Success) return false;

  const Eigen::Matrix4d inv = llt.solve(Eigen::Matrix4d::Identity());
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) out[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] = inv(i, j);
  return true;
}

}  // namespace

ObservationBuildResult build_observation_batch(
  const std::list<Armor> & filtered_armors, const ImageDetections & evidence,
  const core::FrameContext & frame)
{
  ObservationBuildResult result;

  // 1. 证据必须属于本帧。跨帧证据一律不可用，不做"尽力而为"拼接。
  if (
    evidence.key.stream_epoch != frame.key.stream_epoch ||
    evidence.key.frame_id != frame.key.frame_id) {
    result.rejected.push_back({0, Rejection::frame_mismatch});
    return result;
  }

  // 2. 按 observation_id 建立证据索引。ID 是唯一身份；
  //    列表位置和同号码都不能当身份（同一辆车可能同时出现两块装甲）。
  std::map<ObservationId, const ImageDetection *> by_id;
  std::set<ObservationId> ambiguous;
  for (const auto & detection : evidence.detections) {
    if (detection.id == 0 || ambiguous.count(detection.id)) continue;
    if (!by_id.emplace(detection.id, &detection).second) {
      ambiguous.insert(detection.id);
      by_id.erase(detection.id);
    }
  }
  std::set<ObservationId> armor_ids;
  for (const auto & armor : filtered_armors)
    if (armor.observation_id && !armor_ids.insert(*armor.observation_id).second)
      ambiguous.insert(*armor.observation_id);
  for (const auto id : ambiguous) {
    by_id.erase(id);
    result.rejected.push_back({id, Rejection::duplicate_id});
  }

  ObservationBatch batch;
  batch.frame = frame;
  batch.definition = evidence.definition;

  std::set<ObservationId> used;

  for (const auto & armor : filtered_armors) {
    if (!armor.observation_id.has_value()) {
      // 原路径可能没有 ID；corrected 路径要求 ID，缺 ID 不能关联。
      result.rejected.push_back({0, Rejection::unmatched});
      continue;
    }
    const ObservationId id = *armor.observation_id;
    if (ambiguous.count(id)) continue;

    const auto it = by_id.find(id);
    if (it == by_id.end()) {
      result.rejected.push_back({id, Rejection::unmatched});
      continue;
    }
    const ImageDetection & source = *it->second;

    // 3. 同一观测不能被两条最终装甲重复消费。
    if (!used.insert(id).second) {
      result.rejected.push_back({id, Rejection::duplicate_id});
      continue;
    }

    ImageDetection observation = source;
    observation.business_priority = static_cast<int>(armor.priority);

    // 4. 最终角点来自 Decider 过滤后的 Armor，而不是证据里的原始点：
    //    角点修正若发生在 Armor 上，必须用最终几何。
    if (armor.points.size() == 4) {
      for (std::size_t i = 0; i < 4; ++i) {
        observation.geometry.corners[i] = core::PixelPoint{
          static_cast<double>(armor.points[i].x), static_cast<double>(armor.points[i].y)};
      }
      const double cx = (armor.points[0].x + armor.points[1].x + armor.points[2].x +
                         armor.points[3].x) / 4.0;
      const double cy = (armor.points[0].y + armor.points[1].y + armor.points[2].y +
                         armor.points[3].y) / 4.0;
      observation.geometry.center = core::PixelPoint{cx, cy};
      observation.geometry.box = core::PixelBox{
        static_cast<double>(armor.box.x), static_cast<double>(armor.box.y),
        static_cast<double>(armor.box.width), static_cast<double>(armor.box.height)};
      if (frame.original_size.width > 0 && frame.original_size.height > 0) {
        observation.center_normalized = core::PixelPoint{
          cx / frame.original_size.width, cy / frame.original_size.height};
      }
    } else {
      // 点数不是 4：无法与四点物点对应，拒绝而不是补齐。
      result.rejected.push_back({id, Rejection::invalid_geometry});
      continue;
    }

    // 5. 几何合法性：有限、非退化（四点不能共线）。
    bool finite_ok = true;
    for (const auto & c : observation.geometry.corners) {
      if (!finite(c.x) || !finite(c.y)) {
        finite_ok = false;
        break;
      }
    }
    if (!finite_ok) {
      result.rejected.push_back({id, Rejection::invalid_geometry});
      continue;
    }

    const auto & c = observation.geometry.corners;
    const double area =
      0.5 * std::abs(
              (c[1].x - c[0].x) * (c[2].y - c[0].y) - (c[2].x - c[0].x) * (c[1].y - c[0].y)) +
      0.5 * std::abs(
              (c[2].x - c[0].x) * (c[3].y - c[0].y) - (c[3].x - c[0].x) * (c[2].y - c[0].y));
    if (!(area > 1.0)) {  // 面积小于 1 平方像素视为退化
      result.rejected.push_back({id, Rejection::invalid_geometry});
      continue;
    }

    // 6. 类别证据：retain_class_evidence 关闭时不保留，但也不伪造。
    if (!source.classes.mapping_key.empty() && !evidence.definition.weights_key.empty()) {
      observation.classes.mapping_key = source.classes.mapping_key;
    }

    batch.observations.push_back(std::move(observation));
  }

  // 7. 空观测是合法结果（本帧没有可关联的目标），不是错误。
  result.batch = std::move(batch);
  return result;
}

std::optional<InnovationStatistics> evaluate_prior_innovation(
  const Measurement4 & residual, const MeasurementJacobian & H,
  const core::StateCovariance & prior_P, const Covariance4 & R,
  const AssociationConfig & config)
{
  // 1. 配置必须显式给出上分位概率；没有就不做 NIS，而不是用默认阈值放行。
  if (!config.nis_upper_probability.has_value()) return std::nullopt;
  const double probability = *config.nis_upper_probability;
  if (!finite(probability) || probability <= 0 || probability >= 1) return std::nullopt;

  const double threshold = chi2_upper_threshold(probability, 4);
  if (!finite(threshold)) return std::nullopt;

  // 2. S = H P H^T + R
  Eigen::Matrix<double, 4, core::state_dimension> He;
  for (std::size_t r = 0; r < 4; ++r)
    for (std::size_t c = 0; c < core::state_dimension; ++c) He(static_cast<int>(r), static_cast<int>(c)) = H[r][c];

  Eigen::Matrix<double, core::state_dimension, core::state_dimension> Pe;
  for (std::size_t i = 0; i < core::state_dimension; ++i)
    for (std::size_t j = 0; j < core::state_dimension; ++j) Pe(static_cast<int>(i), static_cast<int>(j)) = prior_P[i][j];

  Eigen::Matrix4d Re;
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) Re(i, j) = R[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];

  const Eigen::Matrix4d S = He * Pe * He.transpose() + Re;

  Covariance4 Sc{};
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) Sc[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] = S(i, j);

  // 3. 分解求解 S^-1，不显式求逆。
  Covariance4 Sinv{};
  if (!spd_inverse4(Sc, Sinv)) return std::nullopt;

  Eigen::Vector4d r;
  for (std::size_t i = 0; i < 4; ++i) r[static_cast<int>(i)] = residual[i];
  if (!r.allFinite()) return std::nullopt;

  Eigen::Matrix4d Sinv_e;
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) Sinv_e(i, j) = Sinv[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];

  const double nis = r.transpose() * Sinv_e * r;
  if (!finite(nis) || nis < 0) return std::nullopt;

  InnovationStatistics stats;
  stats.prior_residual = residual;
  stats.prior_S = Sc;
  stats.dimension = 4;
  stats.nis = nis;
  stats.upper_threshold = threshold;
  stats.accepted = nis <= threshold;
  return stats;
}


namespace
{
// 只接受**本帧**的质量记录：旧帧/旧流的记录不能借给当前观测。
const QualityRecord * find_quality(
  const std::vector<QualityRecord> & qualities, ObservationId id,
  const core::FrameKey & frame_key)
{
  for (const auto & record : qualities) {
    if (record.observation_id != id) continue;
    const bool same_frame = record.key.stream_epoch == frame_key.stream_epoch &&
                            record.key.frame_id == frame_key.frame_id;
    if (!same_frame) return nullptr;
    return &record;
  }
  return nullptr;
}
}  // namespace

AcceptedObservationBatch associate_frame(
  const core::EstimateSnapshot & prior, const ObservationBatch & observations,
  const PoseSolveResult & poses, const AssociationConfig & config,
  const NoiseConfig & noise, const std::vector<QualityRecord> & qualities)
{
  AcceptedObservationBatch accepted;
  accepted.key = observations.frame.key;
  accepted.image_time = observations.frame.timing.image_time;
  accepted.prior_state_time = prior.state_time;
  accepted.target_generation = prior.target_generation;
  accepted.geometry_catalog_revision = prior.model.geometry_catalog_revision;

  const std::size_t armor_count = prior.model.armor_count;
  if (armor_count != 2 && armor_count != 3 && armor_count != 4) {
    // 模型未确认时不关联；不猜装甲数。
    for (const auto & o : observations.observations) {
      accepted.rejected.push_back({o.id, Rejection::unmatched});
    }
    return accepted;
  }

  // 1. 同一 prior 上的候选：按观测分组，同观测的多解是备选解释。
  struct Candidate
  {
    ObservationId observation_id = 0;
    std::size_t model_index = 0;
    std::size_t hypothesis_index = 0;
    const PoseHypothesis * pose = nullptr;
    Covariance4 measurement_R{};
    NoiseDecision measurement_noise;
  };

  std::map<ObservationId, std::vector<Candidate>> by_observation;
  std::map<ObservationId, const ImageDetection *> observation_by_id;
  for (const auto & o : observations.observations) observation_by_id[o.id] = &o;

  for (const auto & hypothesis : poses.hypotheses) {
    const auto obs_it = observation_by_id.find(hypothesis.observation_id);
    if (obs_it == observation_by_id.end()) {
      accepted.rejected.push_back({hypothesis.observation_id, Rejection::unmatched});
      continue;
    }

    // 2. 每个候选对**所有**模型索引评估创新，选最小 NIS 的模型。
    //    不先用 prior 强拉再当独立观测：这里只是在同一 prior 上比较解释优劣。
    const auto & measurement = hypothesis.measurement;
    if (!finite(measurement[0]) || !finite(measurement[1]) || !finite(measurement[2]) ||
        !finite(measurement[3])) {
      continue;
    }

    for (std::size_t id = 0; id < armor_count; ++id) {
      const Measurement4 predicted = observe(prior.mean.values, id, armor_count);
      const Measurement4 residual = angle_wrapped_difference(measurement, predicted);
      const MeasurementJacobian H = jacobian(prior.mean.values, id, armor_count);

      // 门控前先做**合法**噪声选择：校准被禁用/不匹配/退化时回退原 R，
      // 且绝不直接使用 pose.calibrated_measurement_R 绕过门控。
      // 质量记录必须原样交给噪声门控：不得把当前位姿的 geometry_key/权重/
      // 点义写进质量记录来"修好"来源绑定。记录缺字段或来自其他观测时，
      // choose_measurement_noise 会给出明确回退原因并退回 legacy R。
      const QualityRecord * raw_quality =
        find_quality(qualities, hypothesis.observation_id, observations.frame.key);
      QualityRecord missing_quality;
      if (raw_quality != nullptr) {
        missing_quality = *raw_quality;
      } else {
        // 只声明本帧/本观测 id；其余绑定留空，由噪声层拒绝校准。
        missing_quality.observation_id = hypothesis.observation_id;
        missing_quality.key = observations.frame.key;
      }
      const QualityRecord & bound_quality =
        raw_quality != nullptr ? *raw_quality : missing_quality;
      const NoiseDecision noise_decision =
        choose_measurement_noise(hypothesis, bound_quality, noise);
      const Covariance4 & R = noise_decision.measurement_R;

      const auto stats = evaluate_prior_innovation(residual, H, prior.covariance, R, config);
      if (!stats.has_value()) continue;

      Candidate candidate;
      candidate.observation_id = hypothesis.observation_id;
      candidate.model_index = id;
      candidate.hypothesis_index = hypothesis.hypothesis_id;
      candidate.pose = &hypothesis;
      candidate.measurement_R = R;
      candidate.measurement_noise = noise_decision;
      by_observation[hypothesis.observation_id].push_back(candidate);
    }
  }

  // 3. 整帧一对一：每条观测最多一个匹配，每个模型索引最多被一条观测占用。
  struct Option
  {
    ObservationId observation_id = 0;
    std::size_t model_index = 0;
    std::size_t hypothesis_index = 0;
    const PoseHypothesis * pose = nullptr;
    Covariance4 measurement_R{};
    NoiseDecision measurement_noise;
    InnovationStatistics innovation;
    double score = 0;
  };

  std::vector<Option> options;
  for (const auto & entry : by_observation) {
    for (const auto & candidate : entry.second) {
      const Measurement4 predicted =
        observe(prior.mean.values, candidate.model_index, armor_count);
      const Measurement4 residual =
        angle_wrapped_difference(candidate.pose->measurement, predicted);
      const MeasurementJacobian H =
        jacobian(prior.mean.values, candidate.model_index, armor_count);
      const Covariance4 & R = candidate.measurement_R;

      const auto stats = evaluate_prior_innovation(residual, H, prior.covariance, R, config);
      if (!stats.has_value() || !stats->accepted) continue;

      Option option;
      option.observation_id = candidate.observation_id;
      option.model_index = candidate.model_index;
      option.hypothesis_index = candidate.hypothesis_index;
      option.pose = candidate.pose;
      option.measurement_R = candidate.measurement_R;
      option.measurement_noise = candidate.measurement_noise;
      option.innovation = *stats;
      option.score = stats->nis;
      options.push_back(option);
    }
  }

  // 按 NIS 升序贪心分配：这是同 prior 上的联合一对一，不是逐条独立接受。
  std::sort(options.begin(), options.end(), [](const Option & a, const Option & b) {
    return a.score < b.score;
  });

  std::set<ObservationId> used_observations;
  std::set<std::size_t> used_models;
  for (const auto & option : options) {
    if (used_observations.count(option.observation_id)) continue;
    if (used_models.count(option.model_index)) continue;

    // 4. 几何/深度/重投影硬约束：不满足就不是可接受匹配。
    bool geometry_ok = true;
    if (config.max_reprojection_error_px.has_value() &&
        option.pose->reprojection_error_px > *config.max_reprojection_error_px) {
      geometry_ok = false;
    }
    if (config.min_camera_depth_m.has_value() &&
        !(option.pose->minimum_corner_depth_m > *config.min_camera_depth_m)) {
      geometry_ok = false;
    }
    if (!geometry_ok) {
      accepted.rejected.push_back({option.observation_id, Rejection::reprojection_rejected});
      continue;
    }

    // 5. 几何版本必须与 prior 兼容（由 geometry_key 携带）。
    if (
      !option.pose->geometry_key.empty() && !prior.model.geometry.definition_key.empty() &&
      option.pose->geometry_key != prior.model.geometry.definition_key) {
      accepted.rejected.push_back(
        {option.observation_id, Rejection::geometry_definition_mismatch});
      continue;
    }

    used_observations.insert(option.observation_id);
    used_models.insert(option.model_index);

    AcceptedMatch match;
    match.observation_id = option.observation_id;
    match.model_index = option.model_index;
    match.pose = *option.pose;
    match.pose.hypothesis_id = option.hypothesis_index;
    match.innovation = option.innovation;
    match.measurement_R = option.measurement_R;
    match.measurement_noise = option.measurement_noise;
    accepted.matches.push_back(match);
  }

  // 6. 未被接受的观测如实记录，不静默丢弃。
  for (const auto & o : observations.observations) {
    if (used_observations.count(o.id)) continue;
    bool already = false;
    for (const auto & r : accepted.rejected) {
      if (r.observation_id == o.id) {
        already = true;
        break;
      }
    }
    if (!already) accepted.rejected.push_back({o.id, Rejection::innovation_rejected});
  }

  return accepted;
}

CandidateUpdateResult apply_accepted_observations(
  const core::EstimateSnapshot & predicted_prior, const AcceptedObservationBatch & accepted)
{
  CandidateUpdateResult result;

  // 纯候选计算：不改 Target、不续期、不做第二次运动预测。
  if (accepted.matches.empty()) {
    result.reason = Rejection::unmatched;
    return result;
  }

  const std::size_t armor_count = predicted_prior.model.armor_count;
  if (armor_count != 2 && armor_count != 3 && armor_count != 4) {
    result.reason = Rejection::geometry_unconfirmed;
    return result;
  }

  // 代数一致性：批次必须来自同一 prior。
  if (accepted.target_generation != predicted_prior.target_generation) {
    result.reason = Rejection::generation_mismatch;
    return result;
  }

  core::EstimateSnapshot posterior = predicted_prior;

  std::set<ObservationId> consumed;

  for (const auto & match : accepted.matches) {
    // 同一观测只能消费一次（契约 9）。
    if (!consumed.insert(match.observation_id).second) continue;

    // 1. 当前后验（已融合前几块装甲）下的预测测量与雅可比。
    const Measurement4 predicted = observe(posterior.mean.values, match.model_index, armor_count);
    const Measurement4 residual = angle_wrapped_difference(match.pose.measurement, predicted);
    const MeasurementJacobian H = jacobian(posterior.mean.values, match.model_index, armor_count);

    // 2. R 必须与门控**同一份**：用关联阶段选定的 measurement_R。
    //    绝不再回头读 pose.calibrated_measurement_R —— 那会绕过校准门控，
    //    在校准被禁用/拒绝时仍然使用原始标定协方差。
    const Covariance4 & R = match.measurement_R;
    if (!core::is_positive_semidefinite(R, 1e-9)) {
      result.reason = Rejection::invalid_covariance;
      return result;
    }

    Eigen::Matrix<double, 4, core::state_dimension> He;
    for (std::size_t r = 0; r < 4; ++r)
      for (std::size_t c = 0; c < core::state_dimension; ++c)
        He(static_cast<int>(r), static_cast<int>(c)) = H[r][c];

    Eigen::Matrix<double, core::state_dimension, core::state_dimension> Pe;
    for (std::size_t i = 0; i < core::state_dimension; ++i)
      for (std::size_t j = 0; j < core::state_dimension; ++j)
        Pe(static_cast<int>(i), static_cast<int>(j)) = posterior.covariance[i][j];

    Eigen::Matrix4d Re;
    for (int i = 0; i < 4; ++i)
      for (int j = 0; j < 4; ++j) Re(i, j) = R[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];

    const Eigen::Matrix4d S = He * Pe * He.transpose() + Re;

    // 3. 分解求解 K = P H^T S^-1，不显式求逆。
    Eigen::LLT<Eigen::Matrix4d> llt(S);
    if (llt.info() != Eigen::Success) {
      // 数值失败：丢弃整批候选，绝不部分写回。
      result.reason = Rejection::update_failed;
      return result;
    }

    const Eigen::Matrix<double, core::state_dimension, 4> PHt = Pe * He.transpose();
    const Eigen::Matrix<double, core::state_dimension, 4> K = llt.solve(PHt.transpose()).transpose();

    Eigen::Vector4d r;
    for (std::size_t i = 0; i < 4; ++i) r[static_cast<int>(i)] = residual[i];

    const Eigen::Matrix<double, core::state_dimension, 1> dx = K * r;

    for (std::size_t i = 0; i < core::state_dimension; ++i) {
      const double updated = posterior.mean.values[i] + dx[static_cast<int>(i)];
      if (!finite(updated)) {
        result.reason = Rejection::update_failed;
        return result;
      }
      posterior.mean.values[i] = updated;
    }
    // yaw 必须留在 [-pi, pi)。
    posterior.mean.values[static_cast<std::size_t>(core::StateComponent::yaw)] =
      tools::limit_rad(posterior.mean.values[static_cast<std::size_t>(core::StateComponent::yaw)]);

    // 4. P = (I - K H) P，随后强制对称化（数值误差可能破坏对称性）。
    Eigen::Matrix<double, core::state_dimension, core::state_dimension> I =
      Eigen::Matrix<double, core::state_dimension, core::state_dimension>::Identity();
    const Eigen::Matrix<double, core::state_dimension, core::state_dimension> Pn =
      (I - K * He) * Pe;
    const Eigen::Matrix<double, core::state_dimension, core::state_dimension> Psym =
      0.5 * (Pn + Pn.transpose());

    for (std::size_t i = 0; i < core::state_dimension; ++i)
      for (std::size_t j = 0; j < core::state_dimension; ++j) {
        const double v = Psym(static_cast<int>(i), static_cast<int>(j));
        if (!finite(v)) {
          result.reason = Rejection::invalid_covariance;
          return result;
        }
        posterior.covariance[i][j] = v;
      }
  }

  // 5. 候选只携带"用了哪些观测"，不是正式计数，也不续期观测时间。
  for (const auto & id : consumed) result.applied_observation_ids.push_back(id);

  // 后验来自**本帧**的关联结果，必须携带本帧的帧键与时刻。
  // 直接沿用 predicted_prior 的话，source_frame/state_time 仍是上一帧，
  // 正式提交时会因帧不符被拒（frame_mismatch），看似"更新失败"。
  posterior.source_frame = accepted.key;
  posterior.state_time = accepted.image_time;
  posterior.last_accepted_observation_time = accepted.image_time;
  posterior.initialization = core::Initialization::valid;
  result.posterior = posterior;
  result.reason = Rejection::none;
  return result;
}


std::optional<PoseHypothesis> select_initial_observation(
  const ObservationBatch & observations, const PoseSolveResult & poses,
  const AssociationConfig & config)
{
  // 首次发现：真实检测、合法 PnP、几何/类别兼容。
  // 无 prior 不做 NIS（提示词要求 2），所以这里只看硬性的几何与数值资格。

  std::map<ObservationId, const ImageDetection *> by_id;
  for (const auto & o : observations.observations) by_id[o.id] = &o;

  const PoseHypothesis * best = nullptr;

  for (const auto & hypothesis : poses.hypotheses) {
    // 1. 必须有对应检测：位姿不能脱离像素证据独立存在。
    if (by_id.find(hypothesis.observation_id) == by_id.end()) continue;

    // 2. 观测值必须有限且深度为正。
    bool ok = true;
    for (std::size_t i = 0; i < 4; ++i) {
      if (!finite(hypothesis.measurement[i])) ok = false;
    }
    if (!finite(hypothesis.measurement[2]) || !(hypothesis.measurement[2] > 0)) ok = false;
    if (!(hypothesis.minimum_corner_depth_m > 0)) ok = false;
    if (!ok || !finite(hypothesis.reprojection_error_px) || !finite(hypothesis.minimum_corner_depth_m)) continue;

    // 3. 重投影/深度阈值（若配置给出）。
    if (config.max_reprojection_error_px.has_value() &&
        hypothesis.reprojection_error_px > *config.max_reprojection_error_px) {
      continue;
    }
    if (config.min_camera_depth_m.has_value() &&
        !(hypothesis.minimum_corner_depth_m > *config.min_camera_depth_m)) {
      continue;
    }

    // 4. 几何必须被确认过（未知物点不能初始化）。
    if (hypothesis.geometry_key.empty()) continue;

    // Business ranking selects the detection. Reprojection ranks only the
    // alternative PnP interpretations of that same detection.
    const auto & detection = *by_id.at(hypothesis.observation_id);
    bool preferred = best == nullptr;
    if (best) {
      const auto & previous = *by_id.at(best->observation_id);
      const int priority = detection.business_priority.value_or(std::numeric_limits<int>::max());
      const int old_priority = previous.business_priority.value_or(std::numeric_limits<int>::max());
      const auto distance = [&](const ImageDetection & d) {
        return std::hypot(d.geometry.center.x-observations.frame.original_size.width/2.0,
                          d.geometry.center.y-observations.frame.original_size.height/2.0);
      };
      if (hypothesis.observation_id == best->observation_id)
        preferred = hypothesis.reprojection_error_px < best->reprojection_error_px;
      else if (priority != old_priority) preferred = priority < old_priority;
      else if (distance(detection) != distance(previous)) preferred = distance(detection) < distance(previous);
      else preferred = hypothesis.observation_id < best->observation_id;
    }
    if (preferred) best = &hypothesis;
  }

  if (best == nullptr) return std::nullopt;
  return *best;
}

}  // namespace auto_aim::observation
