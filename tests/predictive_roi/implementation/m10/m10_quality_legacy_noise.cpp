// M10 验收：g4_noise_legacy_and_calibration_gate
//
// 核心命题：
//   - 默认 R 逐项等同于原几何模型（独立算例，不用被测函数生成期望值）；
//   - confidence 不是定位方差，质量缺失不构造 R；
//   - 无兼容、独立验证过的标定资产时明确回退并记录原因；
//   - 资产必须权重/点义/尺寸匹配；退化处不靠线性传播放行；
//   - 最终 R 同时用于门控和后验（本测试核对 legacy 公式与关联实现一致）。
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

#include <Eigen/Dense>
#include <yaml-cpp/yaml.h>

#include "tasks/auto_aim/observation/association.hpp"
#include "tasks/auto_aim/observation/quality.hpp"
#include "tasks/auto_aim/core/geometry.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tools/math_tools.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;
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

// 独立参考：原 Target::update_ypda 的**世界系**公式，但不调用被测实现。
// center_yaw = atan2(world.y, world.x) 已由 Solver 放进 measurement[0]；
// 相机系 atan2(translation_camera[1], translation_camera[0]) 是错误口径。
observation::Covariance4 independent_legacy_R(const observation::PoseHypothesis & pose)
{
  const double delta = tools::limit_rad(pose.measurement[3] - pose.measurement[0]);
  observation::Covariance4 R{};
  R[0][0] = 4e-3;
  R[1][1] = 4e-3;
  R[2][2] = std::log(std::abs(delta) + 1.0) + 1.0;
  R[3][3] = std::log(std::abs(pose.measurement[2]) + 1.0) / 200.0 + 9e-2;
  return R;
}

bool same_R(const observation::Covariance4 & a, const observation::Covariance4 & b)
{
  for (std::size_t i = 0; i < 4; ++i) {
    for (std::size_t j = 0; j < 4; ++j) {
      if (std::abs(a[i][j] - b[i][j]) > 1e-12) return false;
    }
  }
  return true;
}

observation::PoseHypothesis make_pose()
{
  observation::PoseHypothesis pose;
  pose.observation_id = 5;
  pose.measurement = {0.2, 0.1, 4.5, 0.9};
  pose.translation_camera_m = {3.2, 1.1, 2.4};
  pose.reprojection_error_px = 0.4;
  pose.minimum_corner_depth_m = 2.0;
  pose.geometry_key = "synthetic_small_v1";
  return pose;
}

observation::QualityRecord make_quality()
{
  observation::QualityRecord quality;
  quality.key = core::FrameKey{1, 9};
  quality.observation_id = 5;
  quality.transform.key = quality.key;
  quality.transform.original_size = core::ImageSize{1440, 1080};
  quality.transform.crop = core::CropRect{100, 100, 400, 400};
  quality.transform.network_size = core::ImageSize{640, 640};
  quality.transform.resized_size = core::ImageSize{640, 640};
  quality.transform.scale_x = 1.6;
  quality.transform.scale_y = 1.6;
  quality.weights_key = "legacy_yolo11_weights";
  quality.keypoint_definition_key = "yolo11_four_keypoints_sorted_v1";
  quality.geometry_key = "synthetic_small_v1";
  return quality;
}

observation::NoiseCalibrationAsset make_asset()
{
  observation::NoiseCalibrationAsset asset;
  asset.calibration_key = "independent_calibration_v1";
  asset.independent_dataset_key = "dataset_session_2026_11";
  asset.definition.weights_key = "legacy_yolo11_weights";
  asset.definition.keypoint_definition_key = "yolo11_four_keypoints_sorted_v1";
  asset.network_size = core::ImageSize{640, 640};
  asset.independently_validated = true;
  observation::NoiseModelPayload payload;
  payload.model_key = "independent_noise_model_v1";
  payload.evidence_key = "dataset_session_2026_11";
  payload.model_form = "gaussian_measurement_covariance";
  payload.model_version = "1.0.0";
  payload.applicability = "standard3/yolo11@640";
  payload.measurement_order = "yaw,pitch,distance,armor_yaw";
  payload.covariance_frame = "measurement_ypda";
  payload.units = "rad,m";
  for (std::size_t i = 0; i < 4; ++i) payload.measurement_covariance[i][i] = 1e-3;
  asset.payload = payload;
  return asset;
}

}  // namespace

int main()
{
  std::printf("1) disabled calibration returns the exact legacy geometry R\n");
  {
    auto pose = make_pose();
    const auto quality = make_quality();
    observation::NoiseConfig config;

    const auto decision = observation::choose_measurement_noise(pose, quality, config);
    check(decision.measurement_R == independent_legacy_R(pose), "R equals the independent reference");
    check(!decision.used_calibration, "calibration is not used");
    check(decision.calibration_key.empty(), "no calibration key is reported");
    check(
      decision.fallback_reason == "calibrated_noise_disabled",
      "the fallback reason is explicit");

    // 旧 R 不依赖 confidence，也不依赖质量记录里的未标定字段。
    auto changed_quality = quality;
    changed_quality.localization.blur_indicator = 0.9;
    changed_quality.localization.touches_crop_boundary = true;
    const auto second = observation::choose_measurement_noise(pose, changed_quality, config);
    check(second.measurement_R == decision.measurement_R, "quality metadata does not change the legacy R");

    // 不同测量值必须改变 R 的相应分量，证明确实由几何量计算。
    auto other = pose;
    other.measurement[2] = 9.0;
    other.measurement[3] = 0.1;
    const auto other_decision = observation::choose_measurement_noise(other, quality, config);
    check(
      other_decision.measurement_R[2][2] != decision.measurement_R[2][2],
      "the yaw variance changes with the geometry");
    check(
      other_decision.measurement_R[3][3] != decision.measurement_R[3][3],
      "the distance variance changes with the geometry");
    check(
      other_decision.measurement_R[0][0] == 4e-3 &&
        other_decision.measurement_R[1][1] == 4e-3,
      "the fixed yaw/pitch variances are unchanged");
  }

  std::printf("1b) the legacy R is computed from the real world-frame PnP measurement\n");
  {
    // 真实 Solver：不同云台姿态下对同一世界装甲求解，measurement[0] 必须仍是
    // 世界系 atan2(y, x)，而不是相机系角度；R 由该世界系测量算出。
    Solver solver(std::string(M10_REPOSITORY_ROOT) + "/configs/standard3.yaml");
    core::ArmorGeometry geometry;
    geometry.pnp_object_points = {
      {0, {0.0, 0.0675, 0.028}},
      {1, {0.0, -0.0675, 0.028}},
      {2, {0.0, -0.0675, -0.028}},
      {3, {0.0, 0.0675, -0.028}}};
    geometry.roi_support_points_m = {
      {0, 0.0675, 0.028}, {0, -0.0675, 0.028}, {0, -0.0675, -0.028}, {0, 0.0675, -0.028}};
    geometry.pitch_rad = 15.0 * 3.14159265358979323846 / 180.0;
    geometry.evidence = core::GeometryEvidence::confirmed;
    geometry.feature_kind = core::FeatureKind::rigid_panel_corners;
    geometry.compatible_observation.weights_key = "synthetic_weights_v1";
    geometry.compatible_observation.keypoint_definition_key = "synthetic_corners_v1";
    geometry.definition_key = "synthetic_small_v1";
    geometry.class_mapping_key = "armor_properties_v1";
    geometry.rigid_frame_key = "armor_rigid_v1";
    geometry.armor_name = "three";
    geometry.armor_type = "small";
    geometry.evidence_key = "synthetic_test_asset";

    core::GeometryContext context;
    context.policy = core::GeometryPolicy::allow_legacy_reference;
    context.use = core::GeometryUse::legacy_compatibility_experiment;
    context.catalog.revision = "catalog_rev_1";
    context.catalog.definitions = {geometry};

    // Solver 的帧姿态是 imubody→imuabs，而 set_R_gimbal2world 接收的是
    // gimbal→world。二者由固定安装旋转 A=R_gimbal2imubody 关联：
    // R_gimbal2world = A^T * Q_imubody * A。这里用公开 API 反解 A，
    // 而不是假设 A=I，也不访问私有成员。
    Eigen::Matrix3d A_transpose;
    for (int i = 0; i < 3; ++i) {
      const Eigen::Quaterniond probe(
        Eigen::AngleAxisd(0.37, Eigen::Vector3d::Unit(i)));
      solver.set_R_gimbal2world(probe);
      const Eigen::AngleAxisd mapped(solver.R_gimbal2world());
      A_transpose.col(i) = mapped.axis();
    }
    const Eigen::Matrix3d A = A_transpose.transpose();

    const Eigen::Vector3d xyz{4.05, 2.25, 0.35};
    const double armor_yaw = 0.9;
    for (const double gimbal_yaw : {-0.25, 0.0, 0.25}) {
      const Eigen::Matrix3d R_gimbal2world =
        Eigen::AngleAxisd(gimbal_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      const Eigen::Quaterniond q(
        Eigen::Quaterniond(A * R_gimbal2world * A.transpose()).normalized());
      solver.set_R_gimbal2world(q);
      check(
        (solver.R_gimbal2world() - R_gimbal2world).norm() < 1e-9,
        "the frame quaternion really encodes the intended gimbal yaw");
      const auto pixels = solver.reproject_armor(
        xyz, armor_yaw, ArmorType::small, ArmorName::three);
      check(pixels.size() == 4, "the real solver projects four armor corners");

      observation::ObservationBatch batch;
      batch.frame.key = core::FrameKey{7, 31};
      batch.frame.timing.image_time = core::TimePoint{std::chrono::milliseconds(1200)};
      batch.frame.original_size = core::ImageSize{1440, 1080};
      batch.frame.calibration_key = "standard3";
      batch.frame.pose.q_imubody_to_imuabs_wxyz = {
        q.w(), q.x(), q.y(), q.z()};
      batch.frame.pose.quality = core::PoseQuality::verified;
      batch.definition = geometry.compatible_observation;
      observation::ImageDetection detection;
      detection.id = 5;
      for (std::size_t i = 0; i < 4; ++i) {
        detection.geometry.corners[i] =
          core::PixelPoint{pixels[i].x, pixels[i].y};
      }
      detection.geometry.box = core::PixelBox{0, 0, 1, 1};
      detection.geometry.center = core::PixelPoint{pixels[0].x, pixels[0].y};
      detection.classes.encoding = observation::ScoreEncoding::probabilities;
      detection.classes.mapping_key = "armor_properties_v1";
      detection.classes.class_id = 10;
      detection.classes.class_values.assign(22, 0.01);
      detection.classes.class_values[15] = 0.95;
      detection.classes.color_values.assign(4, 0.01);
      detection.classes.color_values[0] = 0.95;
      detection.classes.number_values.assign(9, 0.01);
      detection.classes.number_values[3] = 0.95;
      detection.confidence = 0.95;
      batch.observations.push_back(detection);

      const auto poses = solver.solve_observations_checked(batch, context);
      check(!poses.hypotheses.empty(), "the real PnP returns a pose for a valid observation");
      if (poses.hypotheses.empty()) continue;

      // IPPE 对平面靶有两个重投影等价的解；不能假定 front() 就是真解。
      // 对每个解用其 ypd 反解世界坐标，验证测量三元组确实编码世界系位置。
      const observation::PoseHypothesis * truth = nullptr;
      for (const auto & hypothesis : poses.hypotheses) {
        const Eigen::Vector3d recovered = tools::ypd2xyz(
          Eigen::Vector3d{hypothesis.measurement[0], hypothesis.measurement[1],
                          hypothesis.measurement[2]});
        check(
          std::abs(
            tools::limit_rad(
              std::atan2(recovered.y(), recovered.x()) - hypothesis.measurement[0])) < 1e-6,
          "measurement[0] is the azimuth of the recovered world position");
        // 合成角点经 float 像素投影，回头 PnP 有毫米到厘米级舍入；
        // 这里只需要识别出对应真实世界位置的那个解。
        if ((recovered - xyz).norm() < 5e-2) truth = &hypothesis;
      }
      check(truth != nullptr, "the true world position is among the PnP solutions");
      if (truth == nullptr) continue;

      const double expected_yaw = std::atan2(xyz.y(), xyz.x());
      const auto R = observation::legacy_geometry_R(*truth);
      check(
        same_R(R, independent_legacy_R(*truth)),
        "the default R reproduces the independent world-frame formula");
      // 相机系方位角是错误口径；若 R 用它，不同云台姿态会得到不同 R22。
      const double camera_yaw = std::atan2(
        truth->translation_camera_m[1], truth->translation_camera_m[0]);
      check(
        std::abs(tools::limit_rad(camera_yaw - expected_yaw)) > 1e-3,
        "the camera-frame angle really differs from the world angle in this setup");
    }
  }

  std::printf("2) quality records carry real coordinates and bindings\n");
  {
    observation::ImageDetection detection;
    detection.id = 77;
    detection.confidence = 0.95;
    detection.geometry.corners = {
      core::PixelPoint{10, 20}, core::PixelPoint{40, 20}, core::PixelPoint{40, 60},
      core::PixelPoint{10, 60}};
    detection.geometry.box = core::PixelBox{10, 20, 30, 40};
    detection.geometry.center = core::PixelPoint{25, 40};
    detection.center_normalized = core::PixelPoint{25.0 / 1440.0, 40.0 / 1080.0};

    observation::KeypointQuality with_covariance;
    with_covariance.error_calibration_key = "independent_calibration_v1";
    for (auto & covariance : with_covariance.calibrated_covariances) {
      covariance = observation::Covariance2{{{0.25, 0.0}, {0.0, 0.5}}};
    }
    detection.quality = with_covariance;

    roi::FrameTransform transform;
    transform.key = core::FrameKey{3, 12};
    transform.original_size = core::ImageSize{1440, 1080};
    transform.crop = core::CropRect{0, 0, 640, 640};
    transform.network_size = core::ImageSize{640, 640};
    transform.resized_size = core::ImageSize{640, 640};
    transform.scale_x = 1.0;
    transform.scale_y = 1.0;

    core::ObservationDefinition definition;
    definition.weights_key = "legacy_yolo11_weights";
    definition.keypoint_definition_key = "yolo11_four_keypoints_sorted_v1";

    const auto record = observation::make_quality_record(
      detection, transform, definition, "synthetic_small_v1");
    check(record.key.frame_id == 12, "the frame key is recorded");
    check(record.observation_id == 77, "the observation id is recorded");
    check(record.transform.network_size.width == 640, "the actual transform is recorded");
    check(record.weights_key == definition.weights_key, "the weights key is recorded");
    check(
      record.keypoint_definition_key == definition.keypoint_definition_key,
      "the keypoint definition is recorded");
    check(record.geometry_key == "synthetic_small_v1", "the geometry key is recorded");
    check(record.independent_keypoint_error_px.has_value(), "the calibrated error is available");
    if (record.independent_keypoint_error_px.has_value()) {
      check(
        std::abs(*record.independent_keypoint_error_px - std::sqrt(0.5)) < 1e-12,
        "the error is the sqrt of the largest calibrated variance, not confidence");
    }

    detection.quality.calibrated_covariances[2].reset();
    const auto missing = observation::make_quality_record(
      detection, transform, definition, "synthetic_small_v1");
    check(
      !missing.independent_keypoint_error_px.has_value(),
      "a missing corner covariance does not produce a fabricated error");

    detection.quality = with_covariance;
    detection.quality.error_calibration_key.clear();
    const auto no_key = observation::make_quality_record(
      detection, transform, definition, "synthetic_small_v1");
    check(
      !no_key.independent_keypoint_error_px.has_value(),
      "calibrated covariances without a calibration key are not used as an error");
  }

  std::printf("3) calibration assets are gated by validation, bindings and size\n");
  {
    observation::NoiseConfig config;
    config.calibrated_noise_enabled = true;

    check(
      !observation::validate_noise_assets(config).empty(),
      "enabled calibration without assets is rejected");

    config.assets.push_back(make_asset());
    check(
      observation::validate_noise_assets(config).empty(),
      "a fully bound, independently validated asset passes");

    auto not_validated = config;
    not_validated.assets[0].independently_validated = false;
    check(
      !observation::validate_noise_assets(not_validated).empty(),
      "a metadata flag alone is not calibration");

    auto no_payload = config;
    no_payload.assets[0].payload.reset();
    check(
      !observation::validate_noise_assets(no_payload).empty(),
      "a validated flag without the actual error-model payload is rejected");

    auto bad_payload = config;
    (*bad_payload.assets[0].payload).measurement_covariance[0][1] = 2.0;
    (*bad_payload.assets[0].payload).measurement_covariance[1][0] = 2.0;
    (*bad_payload.assets[0].payload).measurement_covariance[0][0] = 1.0;
    (*bad_payload.assets[0].payload).measurement_covariance[1][1] = 1.0;
    check(
      !observation::validate_noise_assets(bad_payload).empty(),
      "an indefinite payload covariance is rejected");

    auto no_dataset = config;
    no_dataset.assets[0].independent_dataset_key.clear();
    check(
      !observation::validate_noise_assets(no_dataset).empty(),
      "an asset without an independent dataset key is rejected");

    auto duplicate = config;
    duplicate.assets.push_back(make_asset());
    check(
      !observation::validate_noise_assets(duplicate).empty(),
      "duplicate calibration keys are rejected");

    auto disabled = config;
    disabled.calibrated_noise_enabled = false;
    check(
      observation::validate_noise_assets(disabled).empty(),
      "disabled calibration is valid without assets");
  }

  std::printf("4) unmatched or invalid calibration R falls back with a reason\n");
  {
    auto pose = make_pose();
    pose.calibrated_measurement_R = observation::Covariance4{};
    (*pose.calibrated_measurement_R)[0][0] = 1e-4;
    (*pose.calibrated_measurement_R)[1][1] = 1e-4;
    (*pose.calibrated_measurement_R)[2][2] = 1e-3;
    (*pose.calibrated_measurement_R)[3][3] = 2e-3;
    pose.noise_calibration_key = "independent_calibration_v1";

    observation::NoiseConfig config;
    config.calibrated_noise_enabled = true;
    config.assets.push_back(make_asset());

    const auto quality = make_quality();
    const auto decision = observation::choose_measurement_noise(pose, quality, config);
    check(decision.used_calibration, "a matching validated asset uses calibrated R");
    check(decision.measurement_R == *pose.calibrated_measurement_R, "the calibrated R is used");
    check(decision.calibration_key == "independent_calibration_v1", "the calibration key is reported");
    check(decision.fallback_reason.empty(), "no fallback reason when calibration is used");

    auto wrong_weights = quality;
    wrong_weights.weights_key = "other_weights";
    const auto unmatched = observation::choose_measurement_noise(pose, wrong_weights, config);
    check(!unmatched.used_calibration, "a weights mismatch falls back");
    check(
      unmatched.fallback_reason == "no_matching_validated_calibration_asset",
      "the weights mismatch has an explicit reason");
    check(
      unmatched.measurement_R == independent_legacy_R(pose),
      "the fallback R is still the exact legacy R");

    auto wrong_keypoint = quality;
    wrong_keypoint.keypoint_definition_key = "other_keypoints";
    check(
      !observation::choose_measurement_noise(pose, wrong_keypoint, config).used_calibration,
      "a keypoint-definition mismatch falls back");

    auto wrong_size = quality;
    wrong_size.transform.network_size = core::ImageSize{320, 320};
    check(
      !observation::choose_measurement_noise(pose, wrong_size, config).used_calibration,
      "a network-size mismatch falls back");

    auto mismatched_frame = quality;
    mismatched_frame.key.frame_id = 99;
    const auto frame_mismatch = observation::choose_measurement_noise(
      pose, mismatched_frame, config);
    check(!frame_mismatch.used_calibration, "a quality record from another frame falls back");
    check(
      frame_mismatch.fallback_reason == "quality_transform_frame_mismatch",
      "the frame mismatch is explicit");

    auto wrong_key = pose;
    wrong_key.noise_calibration_key = "another_calibration";
    const auto mismatched_key = observation::choose_measurement_noise(
      wrong_key, quality, config);
    check(!mismatched_key.used_calibration, "a pose/asset calibration-key mismatch falls back");
    check(
      mismatched_key.fallback_reason == "pose_calibration_key_mismatch",
      "the key mismatch is explicit");

    auto no_key = pose;
    no_key.noise_calibration_key.clear();
    check(
      !observation::choose_measurement_noise(no_key, quality, config).used_calibration,
      "a pose without a calibration key falls back");

    // 没有逐观测 R 时，只能使用该资产自身的已验证载荷；不能回退后
    // 又悄悄读取另一个资产的协方差，也不能凭空构造。
    auto no_calibrated_R = pose;
    no_calibrated_R.calibrated_measurement_R.reset();
    const auto payload_decision =
      observation::choose_measurement_noise(no_calibrated_R, quality, config);
    check(payload_decision.used_calibration, "the validated payload supplies R when pose has none");
    check(
      payload_decision.measurement_R == config.assets[0].payload->measurement_covariance,
      "the payload covariance is used verbatim");

    auto invalid_payload_form = config;
    invalid_payload_form.assets[0].payload->model_form = "unfrozen_form";
    const auto invalid_form_decision =
      observation::choose_measurement_noise(pose, quality, invalid_payload_form);
    check(!invalid_form_decision.used_calibration, "an unsupported model form falls back");
    check(
      invalid_form_decision.fallback_reason.find("noise_payload_unsupported_model_form") !=
        std::string::npos,
      "the model-form rejection has an explicit reason");
  }

  std::printf("5) degenerate geometries do not pass as a small covariance\n");
  {
    auto pose = make_pose();
    observation::Covariance4 calibrated{};
    for (std::size_t i = 0; i < 4; ++i) calibrated[i][i] = 1e-6;
    pose.calibrated_measurement_R = calibrated;
    pose.noise_calibration_key = "independent_calibration_v1";

    observation::NoiseConfig config;
    config.calibrated_noise_enabled = true;
    config.assets.push_back(make_asset());
    const auto quality = make_quality();

    auto zero_distance = pose;
    zero_distance.measurement[2] = 0.0;
    check(
      !observation::choose_measurement_noise(zero_distance, quality, config).used_calibration,
      "a zero distance is degenerate");

    auto negative_distance = pose;
    negative_distance.measurement[2] = -1.0;
    const auto negative = observation::choose_measurement_noise(
      negative_distance, quality, config);
    check(!negative.used_calibration, "a negative distance is degenerate");
    check(negative.fallback_reason == "degenerate_distance", "the degenerate reason is explicit");

    auto zero_depth = pose;
    zero_depth.minimum_corner_depth_m = 0.0;
    const auto zero_depth_decision =
      observation::choose_measurement_noise(zero_depth, quality, config);
    check(!zero_depth_decision.used_calibration, "zero corner depth is degenerate");
    check(
      zero_depth_decision.fallback_reason == "degenerate_corner_depth",
      "the corner-depth reason is explicit");

    auto nan_reprojection = pose;
    nan_reprojection.reprojection_error_px = std::numeric_limits<double>::quiet_NaN();
    check(
      !observation::choose_measurement_noise(nan_reprojection, quality, config).used_calibration,
      "a non-finite reprojection is degenerate");

    auto non_psd = pose;
    (*non_psd.calibrated_measurement_R)[0][0] = -1.0;
    const auto non_psd_decision =
      observation::choose_measurement_noise(non_psd, quality, config);
    check(!non_psd_decision.used_calibration, "a non-PSD calibrated R falls back");
    check(
      non_psd_decision.fallback_reason == "calibrated_R_not_psd",
      "the non-PSD reason is explicit");
  }

  std::printf("6) the legacy formula is the one actually used by association\n");
  {
    const auto pose = make_pose();
    const auto reference = independent_legacy_R(pose);
    observation::NoiseConfig config;
    const auto decision = observation::choose_measurement_noise(pose, make_quality(), config);
    check(
      same_R(decision.measurement_R, reference),
      "measurement noise selection reproduces the association legacy formula");
  }

  std::printf("7) the selected R is used by both the gate and the posterior\n");
  {
    using C = core::StateComponent;
    const core::FrameKey key{1, 9};
    const auto image_time = core::TimePoint{std::chrono::milliseconds(1016)};

    auto make_prior = [&](double variance) {
      core::EstimateSnapshot prior;
      prior.mean.values[static_cast<std::size_t>(C::center_x)] = 6.0;
      prior.mean.values[static_cast<std::size_t>(C::center_y)] = 0.0;
      prior.mean.values[static_cast<std::size_t>(C::center_z)] = 0.0;
      prior.mean.values[static_cast<std::size_t>(C::yaw)] = kPi;
      prior.mean.values[static_cast<std::size_t>(C::radius)] = 0.35;
      for (std::size_t i = 0; i < core::state_dimension; ++i)
        for (std::size_t j = 0; j < core::state_dimension; ++j)
          prior.covariance[i][j] = (i == j) ? variance : 0.0;
      prior.model.armor_count = 3;
      prior.model.rules.kind = core::ModelKind::normal;
      prior.model.armor_name = "three";
      prior.model.armor_type = "small";
      prior.model.geometry.definition_key = "synthetic_small_v1";
      prior.model.geometry_catalog_revision = "catalog_rev_1";
      prior.target_generation = 5;
      prior.state_revision = 3;
      prior.state_time = image_time;
      prior.last_accepted_observation_time = core::TimePoint{std::chrono::milliseconds(984)};
      prior.initialization = core::Initialization::valid;
      prior.calibration_key = "standard3";
      return prior;
    };

    // 与关联实现独立的 h(x, id=0) 计算：直接由状态生成测量。
    auto predicted_measurement = [&](const core::EstimateSnapshot & prior, double yaw_offset) {
      const double yaw = prior.mean.values[static_cast<std::size_t>(C::yaw)];
      const double radius = prior.mean.values[static_cast<std::size_t>(C::radius)];
      const double angle = tools::limit_rad(yaw);
      const Eigen::Vector3d xyz{
        prior.mean.values[static_cast<std::size_t>(C::center_x)] - radius * std::cos(angle),
        prior.mean.values[static_cast<std::size_t>(C::center_y)] - radius * std::sin(angle),
        prior.mean.values[static_cast<std::size_t>(C::center_z)]};
      const Eigen::Vector3d ypd = tools::xyz2ypd(xyz);
      return observation::Measurement4{
        ypd[0] + yaw_offset, ypd[1], ypd[2], tools::limit_rad(angle)};
    };

    auto make_batch = [&](const observation::Measurement4 & measurement) {
      observation::ObservationBatch batch;
      batch.frame.key = key;
      batch.frame.timing.image_time = image_time;
      batch.frame.original_size = core::ImageSize{1440, 1080};
      batch.definition.weights_key = "legacy_yolo11_weights";
      batch.definition.keypoint_definition_key = "yolo11_four_keypoints_sorted_v1";
      observation::ImageDetection detection;
      detection.id = 5;
      detection.geometry.corners = {
        core::PixelPoint{700, 500}, core::PixelPoint{740, 500}, core::PixelPoint{740, 540},
        core::PixelPoint{700, 540}};
      detection.geometry.box = core::PixelBox{700, 500, 40, 40};
      detection.geometry.center = core::PixelPoint{720, 520};
      batch.observations.push_back(detection);

      observation::PoseSolveResult poses;
      poses.key = key;
      auto pose = make_pose();
      pose.measurement = measurement;
      poses.hypotheses.push_back(pose);
      return std::make_pair(batch, poses);
    };

    observation::AssociationConfig association;
    association.nis_upper_probability = 0.95;
    association.min_camera_depth_m = 0.05;

    auto calibrated_pose = make_pose();
    observation::Covariance4 calibrated{};
    for (std::size_t i = 0; i < 4; ++i) calibrated[i][i] = 1e-6;
    calibrated_pose.calibrated_measurement_R = calibrated;
    calibrated_pose.noise_calibration_key = "independent_calibration_v1";

    observation::NoiseConfig legacy_noise;
    observation::NoiseConfig calibrated_noise;
    calibrated_noise.calibrated_noise_enabled = true;
    calibrated_noise.assets.push_back(make_asset());

    const auto prior = make_prior(0.01);
    auto pair = make_batch(predicted_measurement(prior, 0.0));
    observation::PoseSolveResult poses = pair.second;
    poses.hypotheses[0] = calibrated_pose;
    poses.hypotheses[0].measurement = predicted_measurement(prior, 0.0);

    const auto quality = make_quality();
    const auto accepted = observation::associate_frame(
      prior, pair.first, poses, association, calibrated_noise, {quality});
    check(!accepted.matches.empty(), "the calibrated observation is associated");
    if (!accepted.matches.empty()) {
      const auto & match = accepted.matches[0];
      check(match.measurement_noise.used_calibration, "the gate used calibrated noise");
      check(match.measurement_R == calibrated, "the match carries the selected calibrated R");

      const auto posterior = observation::apply_accepted_observations(prior, accepted);
      check(posterior.posterior.has_value(), "the posterior update succeeds");

      const auto legacy_accepted = observation::associate_frame(
        prior, pair.first, poses, association, legacy_noise, {quality});
      check(!legacy_accepted.matches.empty(), "the legacy observation is associated");
      const auto legacy_posterior =
        observation::apply_accepted_observations(prior, legacy_accepted);
      check(legacy_posterior.posterior.has_value(), "the legacy posterior succeeds");
      if (posterior.posterior.has_value() && legacy_posterior.posterior.has_value()) {
        bool differs = false;
        for (std::size_t i = 0; i < core::state_dimension && !differs; ++i)
          for (std::size_t j = 0; j < core::state_dimension && !differs; ++j)
            differs = std::abs(
                        posterior.posterior->covariance[i][j] -
                        legacy_posterior.posterior->covariance[i][j]) > 1e-12;
        check(differs, "the posterior uses the selected R, not a second legacy R");
      }
    }

    // 门控本身必须用选定 R：极小 R + 不可忽略残差会拒绝，而 legacy 会接受。
    const auto tight_prior = make_prior(1e-8);
    auto tight_pair = make_batch(predicted_measurement(tight_prior, 0.1));
    observation::PoseSolveResult tight_poses = tight_pair.second;
    auto tight_calibrated = calibrated_pose;
    for (std::size_t i = 0; i < 4; ++i) (*tight_calibrated.calibrated_measurement_R)[i][i] = 1e-9;
    tight_calibrated.measurement = predicted_measurement(tight_prior, 0.1);
    tight_poses.hypotheses[0] = tight_calibrated;

    const auto rejected_by_calibration = observation::associate_frame(
      tight_prior, tight_pair.first, tight_poses, association, calibrated_noise, {quality});
    check(
      rejected_by_calibration.matches.empty(),
      "the gate rejects a residual that is large relative to the selected calibrated R");

    const auto accepted_by_legacy = observation::associate_frame(
      tight_prior, tight_pair.first, tight_poses, association, legacy_noise, {quality});
    check(
      !accepted_by_legacy.matches.empty(),
      "the same residual is accepted when the legacy R is selected");

    // 质量来源绑定错误时不得借用校准 R。
    auto wrong_geometry = quality;
    wrong_geometry.geometry_key = "other_geometry";
    const auto rejected_geometry = observation::associate_frame(
      prior, pair.first, poses, association, calibrated_noise, {wrong_geometry});
    check(!rejected_geometry.matches.empty(), "legacy association still accepts the geometry");
    if (!rejected_geometry.matches.empty()) {
      check(
        !rejected_geometry.matches[0].measurement_noise.used_calibration,
        "a quality record from another geometry cannot lend its calibrated R");
      check(
        rejected_geometry.matches[0].measurement_noise.fallback_reason ==
          "quality_geometry_mismatch",
        "the geometry mismatch has an explicit fallback reason");
      check(
        rejected_geometry.matches[0].measurement_R ==
          independent_legacy_R(poses.hypotheses[0]),
        "the fallback R is the legacy formula");
    }
  }

  std::printf("checks=%d failures=%d\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
