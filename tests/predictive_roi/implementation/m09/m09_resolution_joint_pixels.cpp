// M09 验收：g4_resolution_joint_pixels_hysteresis
//
// 只测选择逻辑：ROI 扩张后重新检查网络像素、保持时间/滞回按真实时刻、
// 上一轮质量只能提高门槛且不得使用本帧未来检测、缺档位回全图 640。
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "tasks/auto_aim/roi/resolution.hpp"
#include "tasks/auto_aim/solver.hpp"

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

using namespace auto_aim;

core::ObservationDefinition definition(const std::string & weights, const std::string & kp)
{
  core::ObservationDefinition d;
  d.weights_key = weights;
  d.keypoint_definition_key = kp;
  return d;
}

roi::ModelVariantAsset asset(
  const std::string & key, int size, const std::string & layout,
  const std::string & weights, const std::string & kp)
{
  roi::ModelVariantAsset a;
  a.variant_key = key;
  a.model_path = "/synthetic/" + key + ".xml";
  a.semantic_weights_key = weights;
  a.output_layout_key = layout;
  a.definition = definition(weights, kp);
  a.input_size = core::ImageSize{size, size};
  return a;
}

roi::PreparedVariant prepared(const roi::ModelVariantAsset & a)
{
  roi::PreparedVariant p;
  p.asset = a;
  p.actual_input_shape = {1, 3, a.input_size.height, a.input_size.width};
  if (a.output_layout_key.find("yolov5") != std::string::npos) {
    p.actual_output_shapes = {{1, 25200, 22}};
  } else {
    p.actual_output_shapes = {{1, 50, 8400}};
  }
  p.compiled = true;
  p.warmed_up = true;
  p.decoder_verified = true;
  p.compilation_time = core::Seconds{0.1};
  p.warmup_time = core::Seconds{0.01};
  return p;
}

roi::ResolutionConfig make_config()
{
  roi::ResolutionConfig c;
  c.enabled = true;
  c.variants = {
    asset("full640", 640, "yolo11_anchors_v1", "weights_v11", "kp_v11"),
    asset("small320", 320, "yolo11_anchors_v1", "weights_v11", "kp_v11")};
  c.full_search_variant_key = "full640";
  c.minimum_feature_span_network_px = 80.0;
  c.switch_hysteresis_ratio = 0.1;
  c.minimum_hold_time = core::Seconds{0.2};
  c.maximum_quality_age = core::Seconds{0.1};
  return c;
}

core::FrameContext make_frame(std::uint64_t id)
{
  core::FrameContext f;
  f.key.stream_epoch = 3;
  f.key.frame_id = id;
  f.original_size = {1440, 1080};
  f.timing.image_time = core::TimePoint{std::chrono::milliseconds(1000)};
  f.timing.meaning = core::TimestampMeaning::exposure_aligned;
  f.calibration_key = "standard3";
  f.pose.q_imubody_to_imuabs_wxyz = {1, 0, 0, 0};
  f.pose.quality = core::PoseQuality::verified;
  return f;
}

roi::RoiBoundsResult bounds(const core::FrameContext & frame, int width, int height)
{
  roi::RoiBoundsResult b;
  b.key = frame.key;
  b.crop = core::CropRect{100, 100, width, height};
  b.reason = roi::Reason::none;
  return b;
}

roi::ProjectedFeatureScale scale(const core::FrameContext & frame, double span)
{
  roi::ProjectedFeatureScale s;
  s.key = frame.key;
  s.target_generation = 5;
  s.minimum_span_original_px = span;
  s.keypoint_definition_key = "kp_v11";
  return s;
}

roi::ResolutionEvidence evidence(
  const core::FrameContext & frame, std::uint64_t generation, double error_px,
  std::chrono::milliseconds age)
{
  roi::ResolutionEvidence e;
  e.key = frame.key;
  --e.key.frame_id;
  e.observation_time = core::TimePoint(frame.timing.image_time - age);
  e.target_generation = generation;
  e.minimum_feature_span_original_px = 40.0;
  e.localization_error_original_px = error_px;
  e.quality_evidence_key = "synthetic_quality";
  return e;
}

core::EstimateSnapshot make_snapshot(double cx, double cy)
{
  core::EstimateSnapshot s;
  using C = core::StateComponent;
  s.mean.values[static_cast<std::size_t>(C::center_x)] = cx;
  s.mean.values[static_cast<std::size_t>(C::center_y)] = cy;
  s.mean.values[static_cast<std::size_t>(C::yaw)] = 3.14159265358979323846;
  s.mean.values[static_cast<std::size_t>(C::radius)] = 0.35;
  for (std::size_t i = 0; i < core::state_dimension; ++i) {
    for (std::size_t j = 0; j < core::state_dimension; ++j) {
      s.covariance[i][j] = (i == j) ? 0.01 : 0.0;
    }
  }

  core::ArmorGeometry g;
  g.pnp_object_points = {
    {0, {0.0, 0.0675, 0.028}},
    {1, {0.0, -0.0675, 0.028}},
    {2, {0.0, -0.0675, -0.028}},
    {3, {0.0, 0.0675, -0.028}}};
  g.roi_support_points_m = {
    {0, 0.12, 0.06}, {0, -0.12, 0.06}, {0, -0.12, -0.06}, {0, 0.12, -0.06}};
  g.pitch_rad = 15.0 * 3.14159265358979323846 / 180.0;
  g.evidence = core::GeometryEvidence::confirmed;
  g.feature_kind = core::FeatureKind::rigid_panel_corners;
  g.compatible_observation = definition("weights_v5", "kp_v5");
  g.definition_key = "synthetic_small_v1";
  g.class_mapping_key = "armor_properties_v1";
  g.rigid_frame_key = "armor_rigid_v1";
  g.armor_name = "three";
  g.armor_type = "small";
  g.evidence_key = "synthetic_test_asset";

  s.model.armor_count = 3;
  s.model.rules.kind = core::ModelKind::normal;
  s.model.armor_name = "three";
  s.model.armor_type = "small";
  s.model.geometry = g;
  s.model.geometry_catalog_revision = "catalog_rev_1";
  s.target_generation = 5;
  s.state_revision = 2;
  s.state_time = core::TimePoint{std::chrono::milliseconds(1000)};
  s.last_accepted_observation_time = core::TimePoint{std::chrono::milliseconds(970)};
  s.initialization = core::Initialization::valid;
  s.calibration_key = "standard3";
  return s;
}

}  // namespace

int main()
{
  const auto config = make_config();
  std::vector<roi::PreparedVariant> variants;
  for (const auto & a : config.variants) variants.push_back(prepared(a));

  check(
    roi::validate_resolution_assets(config, variants).empty(),
    "the synthetic prepared variants pass validation");

  const auto frame = make_frame(10);
  const auto projected = scale(frame, 40.0);

  std::printf("1) the tight ROI chooses the smallest sufficient variant\n");
  {
    const auto tight = bounds(frame, 100, 100);
    const auto decision =
      roi::choose_roi_and_input(frame, tight, projected, {}, {}, variants, config);
    check(decision.reason == roi::Reason::none, "the tight ROI produces a decision");
    check(decision.variant_key == "small320", "the tight ROI selects the 320 variant");
    check(decision.network_size.width == 320, "the selected network size is real");
    check(
      decision.bounds.crop.has_value() &&
        decision.bounds.crop->width == tight.crop->width,
      "the selected bounds are the input bounds, not a rewrite");
  }

  std::printf("2) expanding the ROI re-checks the projected network span\n");
  {
    const auto expanded = bounds(frame, 200, 200);
    const auto decision =
      roi::choose_roi_and_input(frame, expanded, projected, {}, {}, variants, config);
    check(decision.reason == roi::Reason::none, "the expanded ROI produces a decision");
    check(
      decision.variant_key == "full640",
      "the expanded ROI falls back to the 640 variant because 320 no longer meets the span");
  }

  std::printf("3) no variant meets the span: the real full-search 640 remains\n");
  {
    const auto tiny = scale(frame, 5.0);
    const auto tight = bounds(frame, 100, 100);
    const auto decision =
      roi::choose_roi_and_input(frame, tight, tiny, {}, {}, variants, config);
    check(decision.reason == roi::Reason::none, "an unmet span still yields a plan");
    check(decision.variant_key == "full640", "the fallback is the real 640 variant");
    check(decision.network_size.width == 640, "the fallback size is 640");
  }

  std::printf("4) minimum hold time uses real time and does not switch back and forth\n");
  {
    const auto tight = bounds(frame, 100, 100);

    roi::ResolutionState held;
    held.active_variant_key = "full640";
    held.target_generation = 5;
    held.stream_epoch = frame.key.stream_epoch;
    held.last_switch_time = core::TimePoint{frame.timing.image_time - std::chrono::milliseconds(100)};
    const auto held_decision =
      roi::choose_roi_and_input(frame, tight, projected, {}, held, variants, config);
    check(held_decision.variant_key == "full640", "the current variant is held inside the hold time");

    roi::ResolutionState expired = held;
    expired.last_switch_time =
      core::TimePoint{frame.timing.image_time - std::chrono::milliseconds(300)};
    const auto expired_decision =
      roi::choose_roi_and_input(frame, tight, projected, {}, expired, variants, config);
    check(expired_decision.variant_key == "small320", "after the hold time the smaller variant wins");

    roi::ResolutionState future = held;
    future.last_switch_time =
      core::TimePoint{frame.timing.image_time + std::chrono::milliseconds(10)};
    const auto future_decision =
      roi::choose_roi_and_input(frame, tight, projected, {}, future, variants, config);
    check(
      future_decision.variant_key == "small320",
      "a switch timestamp in the future is not treated as a valid hold");

    roi::ResolutionState wrong_generation = held;
    wrong_generation.target_generation = 99;
    const auto generation_decision =
      roi::choose_roi_and_input(frame, tight, projected, {}, wrong_generation, variants, config);
    check(
      generation_decision.variant_key == "small320",
      "a new target generation does not inherit the old hold");

    roi::ResolutionState wrong_stream = held;
    wrong_stream.stream_epoch = frame.key.stream_epoch + 1;
    const auto stream_decision =
      roi::choose_roi_and_input(frame, tight, projected, {}, wrong_stream, variants, config);
    check(
      stream_decision.variant_key == "small320",
      "a new stream does not inherit the old hold");
  }

  std::printf("5) previous quality only raises the network-pixel requirement\n");
  {
    const auto tight = bounds(frame, 100, 100);

    const auto good_quality = evidence(frame, 5, 30.0, std::chrono::milliseconds(50));
    const auto good_decision =
      roi::choose_roi_and_input(frame, tight, projected, good_quality, {}, variants, config);
    check(
      good_decision.variant_key == "small320",
      "a small past localization error still allows the 320 variant");

    const auto poor_quality = evidence(frame, 5, 41.0, std::chrono::milliseconds(50));
    const auto poor_decision =
      roi::choose_roi_and_input(frame, tight, projected, poor_quality, {}, variants, config);
    check(
      poor_decision.variant_key == "full640",
      "a large past localization error raises the requirement to 640");

    const auto stale_quality = evidence(frame, 5, 41.0, std::chrono::milliseconds(500));
    const auto stale_decision =
      roi::choose_roi_and_input(frame, tight, projected, stale_quality, {}, variants, config);
    check(
      stale_decision.variant_key == "small320",
      "a stale quality record is not used");

    const auto future_quality = evidence(frame, 5, 41.0, std::chrono::milliseconds(-10));
    const auto future_decision =
      roi::choose_roi_and_input(frame, tight, projected, future_quality, {}, variants, config);
    check(
      future_decision.variant_key == "small320",
      "this frame's future detection quality cannot decide this frame's input");

    const auto wrong_generation_quality =
      evidence(frame, 9, 41.0, std::chrono::milliseconds(50));
    const auto generation_decision = roi::choose_roi_and_input(
      frame, tight, projected, wrong_generation_quality, {}, variants, config);
    check(
      generation_decision.variant_key == "small320",
      "quality from another target generation is ignored");
  }

  std::printf("6) missing/invalid inputs fall back explicitly, never silently\n");
  {
    const auto tight = bounds(frame, 100, 100);

    auto no_span = projected;
    no_span.minimum_span_original_px.reset();
    const auto no_span_decision =
      roi::choose_roi_and_input(frame, tight, no_span, {}, {}, variants, config);
    check(
      no_span_decision.variant_key == "full640",
      "a missing projected span falls back to the full 640 variant");
    check(
      no_span_decision.reason == roi::Reason::invalid_projection,
      "the reason records the missing projection evidence");

    auto other_frame_bounds = tight;
    other_frame_bounds.key.frame_id = 99;
    const auto frame_decision =
      roi::choose_roi_and_input(frame, other_frame_bounds, projected, {}, {}, variants, config);
    check(
      frame_decision.reason == roi::Reason::frame_mismatch,
      "bounds from another frame are rejected");

    auto no_crop = tight;
    no_crop.crop.reset();
    no_crop.reason = roi::Reason::invalid_roi;
    const auto no_crop_decision =
      roi::choose_roi_and_input(frame, no_crop, projected, {}, {}, variants, config);
    check(
      no_crop_decision.variant_key == "full640",
      "a missing crop still yields the full-search variant");
    check(
      no_crop_decision.reason == roi::Reason::invalid_roi,
      "the missing crop keeps its reason");

    auto not_warmed = variants;
    not_warmed[1].warmed_up = false;
    const auto not_warmed_decision =
      roi::choose_roi_and_input(frame, tight, projected, {}, {}, not_warmed, config);
    check(
      not_warmed_decision.reason == roi::Reason::invalid_configuration,
      "a non-warmed variant keeps resolution disabled");

    auto no_full = variants;
    no_full.erase(no_full.begin());
    const auto no_full_decision =
      roi::choose_roi_and_input(frame, tight, projected, {}, {}, no_full, config);
    check(
      no_full_decision.reason == roi::Reason::unsupported_backend,
      "a missing full-search instance is an explicit backend failure");

    auto disabled = config;
    disabled.enabled = false;
    const auto disabled_decision =
      roi::choose_roi_and_input(frame, tight, projected, {}, {}, variants, disabled);
    check(
      disabled_decision.reason == roi::Reason::roi_disabled,
      "a disabled resolution block reports roi_disabled");
    check(
      disabled_decision.bounds.crop.has_value() &&
        disabled_decision.bounds.crop->width == tight.crop->width,
      "the disabled block leaves bounds untouched");
  }

  std::printf("7) projected feature scale uses this frame's geometry, not future detections\n");
  {
    const std::string path = std::string(M09_REPOSITORY_ROOT) + "/configs/standard3.yaml";
    Solver solver(path);
    const auto snapshot = make_snapshot(6.0, 0.0);
    const auto frame2 = make_frame(2);
    const auto projected_scale = roi::estimate_projected_feature_scale(snapshot, solver, frame2);
    check(
      projected_scale.minimum_span_original_px.has_value(),
      "a valid snapshot yields a projected feature span");
    if (projected_scale.minimum_span_original_px.has_value()) {
      check(
        std::isfinite(*projected_scale.minimum_span_original_px) &&
          *projected_scale.minimum_span_original_px > 0,
        "the projected feature span is finite and positive");
    }
    check(
      projected_scale.key.frame_id == frame2.key.frame_id,
      "the scale carries its own frame key");
    check(
      projected_scale.keypoint_definition_key == "kp_v5",
      "the scale carries the keypoint definition binding");

    auto invalid = snapshot;
    invalid.initialization = core::Initialization::uninitialized;
    const auto invalid_scale = roi::estimate_projected_feature_scale(invalid, solver, frame2);
    check(
      !invalid_scale.minimum_span_original_px.has_value(),
      "an invalid estimate does not produce a feature span");
  }

  std::printf("8) frame/stream/generation binding and declared-asset allow-list\n");
  {
    const auto tight = bounds(frame, 100, 100);

    auto stale_scale = projected;
    stale_scale.key.frame_id = frame.key.frame_id + 1;
    const auto stale_scale_decision =
      roi::choose_roi_and_input(frame, tight, stale_scale, {}, {}, variants, config);
    check(
      stale_scale_decision.reason == roi::Reason::frame_mismatch,
      "a projected scale from an older frame is rejected");
    check(
      stale_scale_decision.variant_key == "full640",
      "a stale scale cannot choose a smaller variant");

    auto old_stream_quality = evidence(frame, 5, 41.0, std::chrono::milliseconds(50));
    old_stream_quality.key.stream_epoch = frame.key.stream_epoch - 1;
    const auto old_stream_decision = roi::choose_roi_and_input(
      frame, tight, projected, old_stream_quality, {}, variants, config);
    check(
      old_stream_decision.variant_key == "small320",
      "quality from another stream epoch cannot raise the requirement");

    roi::ResolutionState old_generation;
    old_generation.active_variant_key = "full640";
    old_generation.target_generation = 99;
    old_generation.stream_epoch = frame.key.stream_epoch;
    old_generation.last_switch_time =
      core::TimePoint{frame.timing.image_time - std::chrono::milliseconds(500)};
    const auto small_span = scale(frame, 27.0);
    const auto fresh = roi::choose_roi_and_input(
      frame, tight, small_span, {}, {}, variants, config);
    const auto inherited = roi::choose_roi_and_input(
      frame, tight, small_span, {}, old_generation, variants, config);
    check(
      inherited.variant_key == fresh.variant_key,
      "a new target generation does not inherit the old variant hysteresis");
    check(
      inherited.variant_key == "small320",
      "the new generation uses the variant chosen by this frame's span");

    auto with_undeclared = variants;
    auto undeclared = prepared(
      asset("undeclared64", 64, "yolo11_anchors_v1", "different_weights",
            "incompatible_points"));
    with_undeclared.push_back(undeclared);
    const auto large_span = scale(frame, 1000.0);
    const auto undeclared_decision = roi::choose_roi_and_input(
      frame, tight, large_span, {}, {}, with_undeclared, config);
    check(
      undeclared_decision.variant_key != "undeclared64",
      "an undeclared prepared asset is never selected");
    check(
      undeclared_decision.variant_key == "small320",
      "selection stays inside the declared allow-list");
  }

  std::printf("checks=%d failures=%d\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
