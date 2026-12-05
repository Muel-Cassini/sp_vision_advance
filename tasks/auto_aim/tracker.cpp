#include "tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <map>
#include <tuple>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
Tracker::Tracker(const std::string & config_path, Solver & solver)
: solver_{solver},
  detect_count_(0),
  temp_lost_count_(0),
  state_{"lost"},
  pre_state_{"lost"},
  last_timestamp_(std::chrono::steady_clock::now()),
  omni_target_priority_{ArmorPriority::fifth}
{
  auto yaml = YAML::LoadFile(config_path);
  enemy_color_ = (yaml["enemy_color"].as<std::string>() == "red") ? Color::red : Color::blue;
  min_detect_count_ = yaml["min_detect_count"].as<int>();
  max_temp_lost_count_ = yaml["max_temp_lost_count"].as<int>();
  outpost_max_temp_lost_count_ = yaml["outpost_max_temp_lost_count"].as<int>();
  normal_temp_lost_count_ = max_temp_lost_count_;
}

std::string Tracker::state() const { return state_; }

std::list<Target> Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  if (state_ != "lost" && dt > 0.1) {
    tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }
  // 过滤掉非我方装甲板
  armors.remove_if([&](const auto_aim::Armor & a) { return a.color != enemy_color_; });

  // 过滤前哨站顶部装甲板
  // armors.remove_if([this](const auto_aim::Armor & a) {
  //   return a.name == ArmorName::outpost &&
  //          solver_.oupost_reprojection_error(a, 27.5 * CV_PI / 180.0) <
  //            solver_.oupost_reprojection_error(a, -15 * CV_PI / 180.0);
  // });

  // 优先选择靠近图像中心的装甲板
  armors.sort([](const Armor & a, const Armor & b) {
    cv::Point2f img_center(1440 / 2, 1080 / 2);  // TODO
    auto distance_1 = cv::norm(a.center - img_center);
    auto distance_2 = cv::norm(b.center - img_center);
    return distance_1 < distance_2;
  });

  // 按优先级排序，优先级最高在首位(优先级越高数字越小，1的优先级最高)
  armors.sort(
    [](const auto_aim::Armor & a, const auto_aim::Armor & b) { return a.priority < b.priority; });

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  // 旧路径在 temp_lost 仍会返回旧 target_；本帧是否真正观测成功只能由
  // 上面这一步判定，U 回放据此统计 misses/recovery，不能看 targets 是否非空。
  last_frame_found_ = found;

  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    return {};
  }

  // 收敛效果检测：
  if (
    std::accumulate(
      target_.ekf().recent_nis_failures.begin(), target_.ekf().recent_nis_failures.end(), 0) >=
    (0.4 * target_.ekf().window_size)) {
    tools::logger()->debug("[Target] Bad Converge Found!");
    state_ = "lost";
    return {};
  }

  if (state_ == "lost") return {};

  std::list<Target> targets = {target_};
  return targets;
}

std::tuple<omniperception::DetectionResult, std::list<Target>> Tracker::track(
  const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
  std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  omniperception::DetectionResult switch_target{std::list<Armor>(), t, 0, 0};
  omniperception::DetectionResult temp_target{std::list<Armor>(), t, 0, 0};
  if (!detection_queue.empty()) {
    temp_target = detection_queue.front();
  }

  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  if (state_ != "lost" && dt > 0.1) {
    tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }

  // 优先选择靠近图像中心的装甲板
  armors.sort([](const Armor & a, const Armor & b) {
    cv::Point2f img_center(1440 / 2, 1080 / 2);  // TODO
    auto distance_1 = cv::norm(a.center - img_center);
    auto distance_2 = cv::norm(b.center - img_center);
    return distance_1 < distance_2;
  });

  // 按优先级排序，优先级最高在首位(优先级越高数字越小，1的优先级最高)
  armors.sort([](const Armor & a, const Armor & b) { return a.priority < b.priority; });

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  // 此时主相机画面中出现了优先级更高的装甲板，切换目标
  else if (state_ == "tracking" && !armors.empty() && armors.front().priority < target_.priority) {
    found = set_target(armors, t);
    tools::logger()->debug("auto_aim switch target to {}", ARMOR_NAMES[armors.front().name]);
  }

  // 此时全向感知相机画面中出现了优先级更高的装甲板，切换目标
  else if (
    state_ == "tracking" && !temp_target.armors.empty() &&
    temp_target.armors.front().priority < target_.priority && target_.convergened()) {
    state_ = "switching";
    switch_target = omniperception::DetectionResult{
      temp_target.armors, t, temp_target.delta_yaw, temp_target.delta_pitch};
    omni_target_priority_ = temp_target.armors.front().priority;
    found = false;
    tools::logger()->debug("omniperception find higher priority target");
  }

  else if (state_ == "switching") {
    found = !armors.empty() && armors.front().priority == omni_target_priority_;
  }

  else if (state_ == "detecting" && pre_state_ == "switching") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  // 与单入口 track() 同一语义：记录本帧真实观测成功，而不是“仍有旧目标”。
  last_frame_found_ = found;

  pre_state_ = state_;
  // 更新状态机
  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    return {switch_target, {}};  // 返回switch_target和空的targets
  }

  if (state_ == "lost") return {switch_target, {}};  // 返回switch_target和空的targets

  std::list<Target> targets = {target_};
  return {switch_target, targets};
}

void Tracker::state_machine(bool found)
{
  if (state_ == "lost") {
    if (!found) return;

    state_ = "detecting";
    detect_count_ = 1;
    temp_lost_count_ = 0;
  }

  else if (state_ == "detecting") {
    if (found) {
      detect_count_++;
      if (detect_count_ >= min_detect_count_) state_ = "tracking";
    } else {
      detect_count_ = 0;
      state_ = "lost";
    }
  }

  else if (state_ == "tracking") {
    if (found) return;

    temp_lost_count_ = 1;
    state_ = "temp_lost";
  }

  else if (state_ == "switching") {
    if (found) {
      state_ = "detecting";
    } else {
      temp_lost_count_++;
      if (temp_lost_count_ > 200) state_ = "lost";
    }
  }

  else if (state_ == "temp_lost") {
    if (found) {
      state_ = "tracking";
    } else {
      temp_lost_count_++;
      if (target_.name == ArmorName::outpost)
        //前哨站的temp_lost_count需要设置的大一些
        max_temp_lost_count_ = outpost_max_temp_lost_count_;
      else
        max_temp_lost_count_ = normal_temp_lost_count_;

      if (temp_lost_count_ > max_temp_lost_count_) state_ = "lost";
    }
  }
}

bool Tracker::set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  if (armors.empty()) return false;

  auto & armor = armors.front();
  solver_.solve(armor);

  // 根据兵种优化初始化参数
  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);

  if (is_balance) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
    target_ = Target(armor, t, 0.2, 2, P0_dig);
  }

  else if (armor.name == ArmorName::outpost) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 81, 0.4, 100, 1e-4, 0, 0}};
    target_ = Target(armor, t, 0.2765, 3, P0_dig);
  }

  else if (armor.name == ArmorName::base) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0}};
    target_ = Target(armor, t, 0.3205, 3, P0_dig);
  }

  else {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
    target_ = Target(armor, t, 0.2, 4, P0_dig);
  }

  return true;
}

bool Tracker::update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  target_.predict(t);

  int found_count = 0;
  double min_x = 1e10;  // 画面最左侧
  for (const auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;
    found_count++;
    min_x = armor.center.x < min_x ? armor.center.x : min_x;
  }

  if (found_count == 0) return false;

  for (auto & armor : armors) {
    if (
      armor.name != target_.name || armor.type != target_.armor_type
      //  || armor.center.x != min_x
    )
      continue;

    solver_.solve(armor);

    target_.update(armor);
  }

  return true;
}

// ===========================================================================
// [M05] corrected 主链路：一帧一次正式事务
// ===========================================================================
core::EstimateResult Tracker::estimator_snapshot(
  const std::string & calibration_key, const core::GeometryContext & geometry) const
{
  core::EstimateResult result = target_.kinematic_snapshot();
  if (!result.estimate.has_value()) return result;
  result.estimate->tracker_state = state_;

  // 只读：检查来源标定与几何，绝不把请求的新资产覆写到旧状态。
  if (!calibration_key.empty() && !result.estimate->calibration_key.empty() &&
      calibration_key != result.estimate->calibration_key) {
    result.estimate.reset();
    result.reason = core::EstimateFailure::calibration_mismatch;
    return result;
  }

  if (result.estimate->model.geometry_catalog_revision != geometry.catalog.revision) {
    result.estimate.reset();
    result.reason = core::EstimateFailure::geometry_mismatch;
    return result;
  }

  // 目录里找不到该状态所绑定的几何 → 旧先验失效（契约：版本变更使旧先验失效）。
  if (!result.estimate->model.geometry.definition_key.empty()) {
    bool found = false;
    for (const auto & definition : geometry.catalog.definitions) {
      if (definition.definition_key == result.estimate->model.geometry.definition_key) {
        found = true;
        break;
      }
    }
    if (!found) {
      result.estimate.reset();
      result.reason = core::EstimateFailure::geometry_mismatch;
      return result;
    }
  }

  const core::EstimateFailure failure = core::validate_estimate(*result.estimate);
  if (failure != core::EstimateFailure::none) {
    result.estimate.reset();
    result.reason = failure;
  }
  return result;
}

runtime::TrackingFrameResult Tracker::track_frame(
  std::list<Armor> & armors, const roi::FrameContext & frame, const core::FrameEligibility & eligibility,
  const observation::ImageDetections & evidence, const observation::AssociationConfig & config,
  const core::GeometryContext & geometry, const observation::InitializationConfig & initialization,
  const observation::NoiseConfig & noise, const roi::FrameTransform & transform)
{
  runtime::TrackingFrameResult out;

  out.key = frame.key;
  out.commit.key = frame.key;
  out.commit.kind = core::CommitKind::none;
  const auto finish = [&]() {
    if (out.commit.state_written) {
      pre_state_ = state_;
      if (out.commit.kind == core::CommitKind::reset) state_ = "lost";
      else state_machine(out.found_this_frame);
      if (out.estimate) out.estimate->tracker_state = state_;
      if (out.estimate && state_ != "lost")
        out.targets = std::make_shared<const std::list<Target>>(std::list<Target>{target_});
    }
    return out;
  };

  // ---- 0. 帧资格：不合格不调用任何事务，坏姿态禁止更新（契约 11）----
  if (!eligibility.allow_state_update) {
    out.commit.failure = core::CommitFailure::invalid_candidate;
    out.commit.state_written = false;
    out.commit.resulting_cursor = target_.corrected_ledger_.cursor;
    return finish();
  }

  // Duplicate frames are refused independently of tracking state. A miss may
  // have just moved detecting -> lost, but that does not reopen its frame.
  const auto cursor = target_.commit_cursor();
  if (cursor.last_committed_frame &&
      cursor.last_committed_frame->stream_epoch == frame.key.stream_epoch &&
      cursor.last_committed_frame->frame_id == frame.key.frame_id) {
    out.commit.failure = core::CommitFailure::duplicate_frame;
    out.commit.resulting_cursor = cursor;
    return finish();
  }

  // ---- 1. 证据构建：按 observation_id 连接最终角点与原证据 ----
  const auto build = observation::build_observation_batch(armors, evidence, frame);
  out.rejected_observations = build.rejected;
  if (!build.batch.has_value()) {
    // 证据跨帧/不可用：本帧不写状态。质量记录由 M07 产出，这里不伪造空记录。
    out.commit.failure = core::CommitFailure::invalid_candidate;
    out.commit.resulting_cursor = target_.corrected_ledger_.cursor;
    return finish();
  }
  const observation::ObservationBatch & batch = *build.batch;

  // ---- 2. PnP：只有合法几何才求解；未知几何只保留检测，不产生位姿 ----
  const auto pnp_started = core::Clock::now();
  observation::PoseSolveResult poses = solver_.solve_observations_checked(batch, geometry);
  out.pnp_time = core::Clock::now() - pnp_started;

  out.geometry_resolutions = poses.geometry_resolutions;
  out.rejected_observations.insert(out.rejected_observations.end(), poses.rejected.begin(), poses.rejected.end());
  // ---- 2b. 质量记录：只用本帧真实变换/定义/几何键，不借用别的帧 ----
  // geometry_key 必须与候选位姿实际使用的几何一致，否则 M10 会因
  // quality_geometry_mismatch 永远无法启用合法校准。按 observation_id
  // 从本次 PnP 假设取键；没有位姿的检测保留空键，表示“无可绑定的几何”。
  std::map<observation::ObservationId, std::string> pose_geometry_keys;
  for (const auto & hypothesis : poses.hypotheses) {
    if (!hypothesis.geometry_key.empty()) {
      pose_geometry_keys.emplace(hypothesis.observation_id, hypothesis.geometry_key);
    }
  }
  std::vector<observation::QualityRecord> quality_records;
  quality_records.reserve(evidence.detections.size());
  for (const auto & detection : evidence.detections) {
    const auto key = pose_geometry_keys.find(detection.id);
    quality_records.push_back(observation::make_quality_record(
      detection, transform, evidence.definition,
      key == pose_geometry_keys.end() ? std::string{} : key->second, &frame));
  }
  out.quality_records = quality_records;
  // The checked Solver owns geometry/pose provenance; the configured noise
  // assets are selected here against this frame's actual detector definition.
  for (auto & pose : poses.hypotheses) {
    for (const auto & quality : quality_records) if (quality.observation_id == pose.observation_id) {
      observation::bind_noise_calibration(pose, quality, noise);
      break;
    }
  }
  for (auto & armor : armors) armor.pose_valid = false;
  const auto publish_pose = [&](const observation::PoseHypothesis & pose) {
    for (auto & armor : armors) if (armor.observation_id && *armor.observation_id == pose.observation_id)
      solver_.apply_checked_pose(armor, pose, frame);
  };

  // ---- 3. 先验：从正式状态构造一次（无 prior 则不构造，也不做 NIS）----
  const core::EstimateResult prior_result = target_.kinematic_snapshot();
  const bool has_numeric_prior =
    prior_result.estimate.has_value() && prior_result.reason == core::EstimateFailure::none;
  // A lost target is retained for diagnostics, not association. Reacquisition
  // performs one initialization transaction directly into a new generation.
  const bool has_prior = has_numeric_prior && state_ != "lost";

  // ---- 4. 选择本帧唯一事务（D-2 硬顺序）----
  core::FrameCommitContext transaction;
  transaction.key = frame.key;
  transaction.image_time = frame.timing.image_time;
  transaction.calibration_key = frame.calibration_key;
  transaction.geometry_catalog_revision =
    has_numeric_prior ? prior_result.estimate->model.geometry_catalog_revision : std::string{};

  if (has_numeric_prior && (
      prior_result.estimate->source_frame.stream_epoch != frame.key.stream_epoch ||
      prior_result.estimate->calibration_key != frame.calibration_key ||
      (!geometry.catalog.revision.empty() &&
       prior_result.estimate->model.geometry_catalog_revision != geometry.catalog.revision) ||
      (config.max_observation_age &&
       frame.timing.image_time - prior_result.estimate->last_accepted_observation_time >
         *config.max_observation_age))) {
    transaction.kind = core::CommitKind::reset;
    transaction.expected = target_.commit_cursor();
    // Reset invalidates the old asset, so its context must name that old asset.
    transaction.calibration_key = prior_result.estimate->calibration_key;
    out.commit = target_.reset_corrected_estimate(transaction);
    return finish();
  }
  if (!has_prior) {
    // Screen complete initializable candidates BEFORE business selection. A
    // lower-error plate lacking model/P0/radius evidence cannot veto another.
    observation::PoseSolveResult eligible;
    std::map<std::pair<observation::ObservationId,std::size_t>, observation::InitializationCandidate> candidates;
    const auto generation = target_.commit_cursor().target_generation + 1;
    for (const auto & detection : batch.observations) {
      const auto resolution = observation::resolve_geometry(detection, batch.definition, geometry);
      const observation::InitialModelRule * rule = nullptr;
      if (resolution.geometry) for (const auto & possible : initialization.model_rules) {
        if (possible.model.geometry.definition_key == resolution.geometry->definition_key &&
            possible.model.armor_name == resolution.geometry->armor_name &&
            possible.model.armor_type == resolution.geometry->armor_type &&
            possible.model.geometry_catalog_revision == geometry.catalog.revision) {
          rule = &possible; break;
        }
      }
      if (!rule) {
        out.rejected_observations.push_back({detection.id, observation::Rejection::geometry_definition_mismatch});
        continue;
      }
      auto context=transaction;
      context.kind=core::CommitKind::initialization;
      context.expected=target_.commit_cursor();
      context.geometry_catalog_revision=rule->model.geometry_catalog_revision;
      for (const auto & pose : poses.hypotheses) {
        if (pose.observation_id != detection.id) continue;
        auto initial=observation::make_initial_estimate(pose,resolution,*rule,frame,context,generation);
        if (!initial.candidate || core::validate_commit_candidate(target_.corrected_ledger_,context,
              initial.candidate->estimate) != core::CommitFailure::none) {
          out.rejected_observations.push_back({detection.id, initial.candidate ?
            observation::Rejection::update_failed : initial.reason});
          continue;
        }
        eligible.hypotheses.push_back(pose);
        candidates.emplace(std::make_pair(pose.observation_id,pose.hypothesis_id),*initial.candidate);
      }
    }
    const auto selected=observation::select_initial_observation(batch,eligible,config);
    if (!selected) {
      out.commit.resulting_cursor=target_.commit_cursor();
      return finish();
    }
    const auto & candidate=candidates.at({selected->observation_id,selected->hypothesis_id});
    const auto commit_started=core::Clock::now();
    out.commit=target_.commit_initial_estimate(candidate);
    out.commit_time=core::Clock::now()-commit_started;
    if (out.commit.state_written) {
      next_target_generation_=generation;
      for (const auto & detection : batch.observations)
        if (detection.id==selected->observation_id && detection.business_priority)
          target_.priority=static_cast<ArmorPriority>(*detection.business_priority);
      out.estimate=target_.kinematic_snapshot().estimate;
      publish_pose(*selected);
      out.found_this_frame=true;
    }
    return finish();
  }

  // ---- 5. 有 prior：构造本帧先验（纯预测一次）----
  const core::EstimateSnapshot & prior = *prior_result.estimate;
  const core::EstimateResult predicted = core::propagate_estimate(prior, frame.timing.image_time);
  if (
    !predicted.estimate.has_value() || predicted.reason != core::EstimateFailure::none) {
    // 负 dt 等：不预测。若 prior 已失效则 reset，否则本帧不写入。
    transaction.kind = core::CommitKind::reset;
    transaction.expected = target_.corrected_ledger_.cursor;
    const core::CommitReceipt receipt = target_.reset_corrected_estimate(transaction);
    out.commit = receipt;
    return finish();
  }
  out.formal_prediction_count = 1;
  const core::EstimateSnapshot & prior_at_frame = *predicted.estimate;

  // ---- 6. 联合一对一关联（同一 prior，多解是同观测备选）----
  // 噪声选择在关联内部、门控之前完成；选定 R 随匹配一起返回，
  // 后验更新必须复用它，不能另读 pose.calibrated_measurement_R。
  const auto association_started = core::Clock::now();
  const observation::AcceptedObservationBatch accepted = observation::associate_frame(
    prior_at_frame, batch, poses, config, noise, quality_records);
  out.association_time = core::Clock::now() - association_started;
  out.rejected_observations.insert(out.rejected_observations.end(), accepted.rejected.begin(), accepted.rejected.end());
  for (const auto & match : accepted.matches) {
    out.noise_decisions.push_back(match.measurement_noise);
    out.prior_innovations.push_back(match.innovation);
  }

  if (!accepted.matches.empty()) {
    transaction.kind = core::CommitKind::measurement;
    transaction.expected = target_.corrected_ledger_.cursor;

    const auto commit_started = core::Clock::now();
    const core::CommitReceipt receipt =
      target_.commit_associated_frame(transaction, prior_at_frame, accepted);
    out.commit_time = core::Clock::now() - commit_started;
    out.commit = receipt;
    if (receipt.state_written) {
      for (const auto & match : accepted.matches) publish_pose(match.pose);
      out.found_this_frame = true;
      const core::EstimateResult snapshot = target_.kinematic_snapshot();
      if (snapshot.estimate.has_value()) out.estimate = *snapshot.estimate;
    } else {
      for (const auto & match : accepted.matches)
        out.rejected_observations.push_back({match.observation_id, observation::Rejection::update_failed});
    }
    return finish();
  }

  // Exactly one prediction-only transaction on an eligible miss. It advances
  // x/P/time and revision but never the last accepted observation time.
  auto prediction = prior_at_frame;
  prediction.source_frame = frame.key;
  transaction.kind = core::CommitKind::prediction_only;
  transaction.expected = target_.commit_cursor();
  const auto commit_started = core::Clock::now();
  out.commit = target_.commit_prediction(transaction, prediction);
  out.commit_time = core::Clock::now() - commit_started;
  if (out.commit.state_written) out.estimate = target_.kinematic_snapshot().estimate;

  return finish();
}

}  // namespace auto_aim
