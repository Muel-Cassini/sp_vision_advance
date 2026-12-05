// M05 验收：g0_initialization_model_provenance
//
// 核心命题：11 维初值必须来自"真实检测 + 合法 PnP + 已确认几何 + 有依据的模型规则"，
// 不能用未确认的默认半径/装甲数/协方差拼出一个"看起来能跑"的状态。
#include <cmath>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/core/estimate.hpp"
#include "tasks/auto_aim/observation/association.hpp"
#include "tasks/auto_aim/observation/initialization.hpp"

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

auto_aim::core::FrameContext make_frame()
{
  auto_aim::core::FrameContext frame;
  frame.key.stream_epoch = 1;
  frame.key.frame_id = 10;
  frame.original_size = {1440, 1080};
  frame.timing.image_time = auto_aim::core::TimePoint{std::chrono::milliseconds(1000)};
  frame.calibration_key = "standard3";
  frame.pose.q_imubody_to_imuabs_wxyz = {1, 0, 0, 0};
  return frame;
}

// 一份**已确认**的合成几何（明确标记为测试资产，不是真实新屏）。
auto_aim::core::ArmorGeometry confirmed_geometry()
{
  auto_aim::core::ArmorGeometry g;
  g.armor_name = "three";
  g.armor_type = "small";
  g.definition_key = "synthetic_def_v1";
  g.class_mapping_key = "armor_properties_v1";
  g.evidence = auto_aim::core::GeometryEvidence::confirmed;
  g.pitch_rad = 15.0 * 3.14159265358979323846 / 180.0;
  g.roi_support_points_m = {{0.0, 0.0675, 0.028}, {0.0, -0.0675, 0.028}};
  g.pnp_object_points = {
    {1, {-0.0675, 0.028, 0.0}}, {2, {0.0675, 0.028, 0.0}},
    {3, {0.0675, -0.028, 0.0}}, {4, {-0.0675, -0.028, 0.0}}};
  g.compatible_observation.weights_key = "synthetic_weights_v1";
  g.compatible_observation.keypoint_definition_key = "synthetic_corners_tl_tr_bl_br_v1";
  return g;
}

auto_aim::core::GeometryContext make_context()
{
  auto_aim::core::GeometryContext c;
  c.policy = auto_aim::core::GeometryPolicy::require_confirmed;
  c.use = auto_aim::core::GeometryUse::deployment;
  c.catalog.revision = "rev-1";
  c.catalog.definitions = {confirmed_geometry()};
  return c;
}

auto_aim::observation::PoseHypothesis make_pose()
{
  auto_aim::observation::PoseHypothesis p;
  p.observation_id = 7;
  p.hypothesis_id = 0;
  p.measurement = {0.0, 0.0, 2.0, 0.0};
  p.translation_camera_m = {0.0, 0.0, 2.0};
  p.minimum_corner_depth_m = 2.0;
  p.reprojection_error_px = 0.001;
  p.geometry_key = "synthetic_def_v1";
  return p;
}

auto_aim::observation::InitializationCandidate make_candidate()
{
  auto_aim::observation::InitializationCandidate c;
  c.estimate.mean.values[0] = 0.0;
  c.estimate.model.armor_count = 3;
  c.estimate.initialization = auto_aim::core::Initialization::valid;
  c.consumed_observation_ids = {7};
  return c;
}

auto_aim::core::StateCovariance good_covariance()
{
  auto_aim::core::StateCovariance cov{};
  for (std::size_t i = 0; i < auto_aim::core::state_dimension; ++i) cov[i][i] = 1.0;
  return cov;
}

auto_aim::observation::InitialModelRule good_rule()
{
  auto_aim::observation::InitialModelRule rule;
  rule.model.armor_count = 3;
  rule.model.rules.kind = auto_aim::core::ModelKind::normal;
  rule.model.armor_name = "three";
  rule.model.armor_type = "small";
  rule.model.geometry = confirmed_geometry();
  rule.initial_radius_m = 0.35;
  rule.initial_covariance = good_covariance();
  rule.evidence_key = "synthetic_rule_v1";
  return rule;
}

auto_aim::observation::GeometryResolution good_resolution()
{
  auto_aim::observation::GeometryResolution r;
  r.geometry = confirmed_geometry();
  r.readiness.allow_pnp = true;
  r.readiness.allow_predictive_projection = true;
  return r;
}

auto_aim::core::FrameCommitContext make_transaction(const auto_aim::core::FrameContext & frame)
{
  auto_aim::core::FrameCommitContext t;
  t.key = frame.key;
  t.image_time = frame.timing.image_time;
  t.kind = auto_aim::core::CommitKind::initialization;
  t.calibration_key = frame.calibration_key;
  return t;
}

}  // namespace

int main()
{
  using namespace auto_aim;

  std::printf("1) a fully evidenced initialization is accepted\n");
  {
    const auto frame = make_frame();
    const auto result = observation::make_initial_estimate(
      make_pose(), good_resolution(), good_rule(), frame, make_transaction(frame), 1);

    check(result.reason == observation::Rejection::none, "the well-formed case must be accepted");
    check(result.candidate.has_value(), "it must produce a candidate");
    if (result.candidate.has_value()) {
      const auto & c = *result.candidate;
      check(c.transaction.kind == core::CommitKind::initialization, "the kind must be initialization");
      check(c.consumed_observation_ids.size() == 1, "exactly one observation is consumed");
      check(c.consumed_observation_ids[0] == 7, "and it is the one that was solved");
      check(c.estimate.model.armor_count == 3, "armor count comes from the rule");
      check(
        std::abs(c.estimate.mean.component(core::StateComponent::radius) - 0.35) < 1e-12,
        "radius comes from the rule, not a default");
      check(c.estimate.target_generation == 1, "the generation is the requested next one");
      check(
        c.estimate.state_revision == 0, "initialization starts at revision 0; commit increments it");
      check(c.estimate.initialization == core::Initialization::valid, "the model is marked valid");
      check(c.estimate.state_time == frame.timing.image_time, "state time is the image time");
    }
  }

  std::printf("2) no radius evidence means no initialization (never guess a radius)\n");
  {
    auto rule = good_rule();
    rule.initial_radius_m.reset();
    const auto frame = make_frame();
    const auto result = observation::make_initial_estimate(
      make_pose(), good_resolution(), rule, frame, make_transaction(frame), 1);
    check(!result.candidate.has_value(), "a missing radius must not be silently defaulted");
    check(
      result.reason == observation::Rejection::invalid_geometry,
      "and the reason must be invalid_geometry");
  }

  std::printf("3) no covariance evidence means no initialization\n");
  {
    auto rule = good_rule();
    rule.initial_covariance.reset();
    const auto frame = make_frame();
    const auto result = observation::make_initial_estimate(
      make_pose(), good_resolution(), rule, frame, make_transaction(frame), 1);
    check(!result.candidate.has_value(), "a missing P0 must not become a tiny default");
    check(
      result.reason == observation::Rejection::invalid_covariance,
      "and the reason must be invalid_covariance");
  }

  std::printf("4) non-positive covariance diagonal is rejected\n");
  {
    auto rule = good_rule();
    rule.initial_covariance->at(3)[3] = 0.0; // 零方差 = 声称完全确定
    const auto frame = make_frame();
    const auto result = observation::make_initial_estimate(
      make_pose(), good_resolution(), rule, frame, make_transaction(frame), 1);
    check(!result.candidate.has_value(), "a zero variance is a false certainty claim");
  }

  std::printf("5) unconfirmed geometry cannot initialize\n");
  {
    auto resolution = good_resolution();
    resolution.readiness.allow_pnp = false;
    const auto frame = make_frame();
    const auto result = observation::make_initial_estimate(
      make_pose(), resolution, good_rule(), frame, make_transaction(frame), 1);
    check(!result.candidate.has_value(), "unknown geometry must not initialize");
    check(
      result.reason == observation::Rejection::geometry_unconfirmed,
      "and the reason must be geometry_unconfirmed");
  }

  std::printf("6) a geometry/rule definition mismatch is rejected\n");
  {
    auto rule = good_rule();
    rule.model.geometry.definition_key = "another_def_v2";
    const auto frame = make_frame();
    const auto result = observation::make_initial_estimate(
      make_pose(), good_resolution(), rule, frame, make_transaction(frame), 1);
    check(!result.candidate.has_value(), "a rule bound to another asset must not be used");
    check(
      result.reason == observation::Rejection::geometry_definition_mismatch,
      "and the reason must be a definition mismatch");
  }

  std::printf("7) an invalid pose never initializes\n");
  {
    const auto frame = make_frame();
    {
      auto pose = make_pose();
      pose.measurement[2] = -1.0;  // 负距离
      const auto r = observation::make_initial_estimate(
        pose, good_resolution(), good_rule(), frame, make_transaction(frame), 1);
      check(!r.candidate.has_value(), "negative distance must not initialize");
    }
    {
      auto pose = make_pose();
      pose.minimum_corner_depth_m = 0.0;
      const auto r = observation::make_initial_estimate(
        pose, good_resolution(), good_rule(), frame, make_transaction(frame), 1);
      check(!r.candidate.has_value(), "zero corner depth must not initialize");
    }
    {
      auto pose = make_pose();
      pose.measurement[1] = std::nan("");
      const auto r = observation::make_initial_estimate(
        pose, good_resolution(), good_rule(), frame, make_transaction(frame), 1);
      check(!r.candidate.has_value(), "a NaN measurement must not initialize");
    }
    {
      auto pose = make_pose();
      pose.observation_id = 0;  // 无身份
      const auto r = observation::make_initial_estimate(
        pose, good_resolution(), good_rule(), frame, make_transaction(frame), 1);
      check(!r.candidate.has_value(), "an unidentified pose must not initialize");
    }
  }

  std::printf("8) the transaction must be for this very frame and of initialization kind\n");
  {
    const auto frame = make_frame();

    // (a) 帧不符
    {
      auto tx = make_transaction(frame);
      tx.key.frame_id = 999;
      const auto r = observation::make_initial_estimate(
        make_pose(), good_resolution(), good_rule(), frame, tx, 1);
      check(!r.candidate.has_value(), "a transaction for another frame must be refused");
    }
    // (b) 种类不符
    {
      auto tx = make_transaction(frame);
      tx.kind = core::CommitKind::measurement;
      const auto r = observation::make_initial_estimate(
        make_pose(), good_resolution(), good_rule(), frame, tx, 1);
      check(!r.candidate.has_value(), "initialization must not masquerade as a measurement");
    }
  }

  std::printf("9) validate_initialization_config\n");
  {
    // 空配置合法：只检测采样。
    observation::InitializationConfig empty;
    check(
      observation::validate_initialization_config(empty).empty(),
      "an empty config is legal (detect-only)");

    // 完整配置通过。
    observation::InitializationConfig good;
    good.model_rules = {good_rule()};
    check(
      observation::validate_initialization_config(good).empty(),
      "a fully evidenced config passes");

    // 缺证据键
    {
      auto c = good;
      c.model_rules[0].evidence_key.clear();
      check(
        !observation::validate_initialization_config(c).empty(),
        "a rule without an evidence key is reported");
    }
    // 缺几何键
    {
      auto c = good;
      c.model_rules[0].model.geometry.definition_key.clear();
      check(
        !observation::validate_initialization_config(c).empty(),
        "a rule without a geometry key is reported");
    }
    // 缺初值协方差
    {
      auto c = good;
      c.model_rules[0].initial_covariance.reset();
      check(
        !observation::validate_initialization_config(c).empty(),
        "a rule without P0 is reported");
    }
    // 重复几何
    {
      auto c = good;
      c.model_rules.push_back(good_rule());
      check(
        !observation::validate_initialization_config(c).empty(),
        "two rules for the same asset are reported");
    }
    // 非法装甲数
    {
      auto c = good;
      c.model_rules[0].model.armor_count = 5;
      check(
        !observation::validate_initialization_config(c).empty(),
        "an out-of-range armor count is reported");
    }
    // 未确认模型种类
    {
      auto c = good;
      c.model_rules[0].model.rules.kind = core::ModelKind::unknown;
      check(
        !observation::validate_initialization_config(c).empty(),
        "an unknown model kind is reported");
    }
    // 非法半径
    {
      auto c = good;
      c.model_rules[0].initial_radius_m = -0.1;
      check(
        !observation::validate_initialization_config(c).empty(),
        "a non-positive radius is reported");
    }
  }

  std::printf("m05_initialization_provenance: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
