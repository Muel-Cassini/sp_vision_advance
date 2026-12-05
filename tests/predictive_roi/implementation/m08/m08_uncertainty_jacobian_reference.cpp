// M08 验收：g4_uncertainty_jacobian_reference
//
// 独立参考实现：测试自己读 YAML 标定、自己构造 R_armor2world 与相机变换，
// 用 cv::projectPoints 投影支撑点；不调用被测的 assess 函数生成期望值。
// 检查：状态/姿态扰动的数值雅可比、2x2 像素协方差的有限性与半正定性、
// 以及未标定/未验证相关性时不宣称概率覆盖。
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

#include "m08_test_support.hpp"

namespace
{
using namespace auto_aim;
using namespace m08_test;

struct IndependentModel
{
  Eigen::Matrix3d R_gimbal2imubody;
  Eigen::Matrix3d R_camera2gimbal;
  Eigen::Vector3d t_camera2gimbal;
  Eigen::Matrix3d camera_matrix;
  Eigen::Matrix<double, 1, 5> distort_coeffs;

  static IndependentModel load(const std::string & path)
  {
    const auto yaml = YAML::LoadFile(path);
    IndependentModel model;

    const auto gimbal = yaml["R_gimbal2imubody"].as<std::vector<double>>();
    const auto camera = yaml["R_camera2gimbal"].as<std::vector<double>>();
    const auto translation = yaml["t_camera2gimbal"].as<std::vector<double>>();
    const auto matrix = yaml["camera_matrix"].as<std::vector<double>>();
    const auto distortion = yaml["distort_coeffs"].as<std::vector<double>>();

    model.R_gimbal2imubody =
      Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(gimbal.data());
    model.R_camera2gimbal =
      Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(camera.data());
    model.t_camera2gimbal = Eigen::Map<const Eigen::Vector3d>(translation.data());
    model.camera_matrix =
      Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(matrix.data());
    model.distort_coeffs = Eigen::Map<const Eigen::Matrix<double, 1, 5>>(distortion.data());
    return model;
  }

  Eigen::Matrix3d gimbal2world(const std::array<double, 4> & q) const
  {
    Eigen::Quaterniond quaternion(q[0], q[1], q[2], q[3]);
    quaternion.normalize();
    return R_gimbal2imubody.transpose() * quaternion.toRotationMatrix() * R_gimbal2imubody;
  }

  std::vector<core::PixelPoint> project_supports(
    const core::EstimateSnapshot & estimate, const core::FrameContext & frame) const
  {
    const auto armors = core::enumerate_model_armors(estimate);
    const Eigen::Matrix3d R_gimbal2world = gimbal2world(frame.pose.q_imubody_to_imuabs_wxyz);
    const double pitch = *estimate.model.geometry.pitch_rad;

    std::vector<core::PixelPoint> result;
    for (const auto & armor : armors) {
      const double yaw = armor.yaw_rad;
      const double sy = std::sin(yaw), cy = std::cos(yaw);
      const double sp = std::sin(pitch), cp = std::cos(pitch);
      const Eigen::Matrix3d R_armor2world{
        {cy * cp, -sy, cy * sp}, {sy * cp, cy, sy * sp}, {-sp, 0, cp}};
      const Eigen::Vector3d t_armor2world(
        armor.center_world_m[0], armor.center_world_m[1], armor.center_world_m[2]);

      const Eigen::Matrix3d R_armor2camera =
        R_camera2gimbal.transpose() * R_gimbal2world.transpose() * R_armor2world;
      const Eigen::Vector3d t_armor2camera =
        R_camera2gimbal.transpose() *
        (R_gimbal2world.transpose() * t_armor2world - t_camera2gimbal);

      cv::Mat rvec, tvec;
      cv::eigen2cv(R_armor2camera, rvec);
      cv::eigen2cv(t_armor2camera, tvec);
      // 用 Rodrigues 变体：eigen2cv 得到的 3x3 需要先转成旋转向量。
      cv::Rodrigues(rvec, rvec);

      std::vector<cv::Point3f> points;
      for (const auto & p : estimate.model.geometry.roi_support_points_m) {
        points.emplace_back(
          static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2]));
      }
      cv::Mat camera_cv, distortion_cv;
      cv::eigen2cv(Eigen::Matrix3d(camera_matrix), camera_cv);
      cv::eigen2cv(Eigen::Matrix<double, 1, 5>(distort_coeffs), distortion_cv);
      std::vector<cv::Point2f> image_points;
      cv::projectPoints(points, rvec, tvec, camera_cv, distortion_cv, image_points);
      for (const auto & point : image_points) {
        result.push_back(core::PixelPoint{point.x, point.y});
      }
    }
    return result;
  }
};

struct IndependentJacobian
{
  std::vector<std::array<double, 2 * 11>> state;
  std::vector<std::array<double, 2 * 6>> pose;
};

IndependentJacobian numeric_jacobian(
  const IndependentModel & model, const core::EstimateSnapshot & estimate,
  const core::FrameContext & frame)
{
  IndependentJacobian jacobian;
  const auto base = model.project_supports(estimate, frame);
  const std::size_t count = base.size();
  jacobian.state.assign(count, {});
  jacobian.pose.assign(count, {});

  for (std::size_t component = 0; component < core::state_dimension; ++component) {
    const double scale = std::max(1.0, std::abs(estimate.mean.values[component]));
    const double step = 1e-5 * scale;
    auto plus = estimate;
    auto minus = estimate;
    plus.mean.values[component] += step;
    minus.mean.values[component] -= step;

    const auto plus_points = model.project_supports(plus, frame);
    const auto minus_points = model.project_supports(minus, frame);
    for (std::size_t i = 0; i < count; ++i) {
      jacobian.state[i][component * 2 + 0] =
        (plus_points[i].x - minus_points[i].x) / (2.0 * step);
      jacobian.state[i][component * 2 + 1] =
        (plus_points[i].y - minus_points[i].y) / (2.0 * step);
    }
  }

  for (std::size_t axis = 0; axis < 6; ++axis) {
    const double step = axis < 3 ? 1e-5 : 1e-4;
    std::array<double, 3> rotation_plus{}, rotation_minus{}, translation_plus{},
      translation_minus{};
    if (axis < 3) {
      rotation_plus[axis] = step;
      rotation_minus[axis] = -step;
    } else {
      translation_plus[axis - 3] = step;
      translation_minus[axis - 3] = -step;
    }

    auto plus_frame = frame;
    auto minus_frame = frame;
    {
      Eigen::Quaterniond original(
        frame.pose.q_imubody_to_imuabs_wxyz[0], frame.pose.q_imubody_to_imuabs_wxyz[1],
        frame.pose.q_imubody_to_imuabs_wxyz[2], frame.pose.q_imubody_to_imuabs_wxyz[3]);
      original.normalize();

      const double plus_angle = std::sqrt(
        rotation_plus[0] * rotation_plus[0] + rotation_plus[1] * rotation_plus[1] +
        rotation_plus[2] * rotation_plus[2]);
      if (plus_angle > 0) {
        const Eigen::Vector3d axis(
          rotation_plus[0] / plus_angle, rotation_plus[1] / plus_angle,
          rotation_plus[2] / plus_angle);
        const Eigen::Quaterniond delta(Eigen::AngleAxisd(plus_angle, axis));
        const Eigen::Quaterniond rotated = delta * original;
        plus_frame.pose.q_imubody_to_imuabs_wxyz = {
          rotated.w(), rotated.x(), rotated.y(), rotated.z()};
      }

      const double minus_angle = std::sqrt(
        rotation_minus[0] * rotation_minus[0] + rotation_minus[1] * rotation_minus[1] +
        rotation_minus[2] * rotation_minus[2]);
      if (minus_angle > 0) {
        const Eigen::Vector3d axis(
          rotation_minus[0] / minus_angle, rotation_minus[1] / minus_angle,
          rotation_minus[2] / minus_angle);
        const Eigen::Quaterniond delta(Eigen::AngleAxisd(minus_angle, axis));
        const Eigen::Quaterniond rotated = delta * original;
        minus_frame.pose.q_imubody_to_imuabs_wxyz = {
          rotated.w(), rotated.x(), rotated.y(), rotated.z()};
      }
    }

    auto plus = estimate;
    auto minus = estimate;
    for (std::size_t i = 0; i < 3; ++i) {
      plus.mean.values[static_cast<std::size_t>(i * 2)] -= translation_plus[i];
      minus.mean.values[static_cast<std::size_t>(i * 2)] -= translation_minus[i];
    }

    const auto plus_points = model.project_supports(plus, plus_frame);
    const auto minus_points = model.project_supports(minus, minus_frame);
    for (std::size_t i = 0; i < count; ++i) {
      jacobian.pose[i][axis * 2 + 0] =
        (plus_points[i].x - minus_points[i].x) / (2.0 * step);
      jacobian.pose[i][axis * 2 + 1] =
        (plus_points[i].y - minus_points[i].y) / (2.0 * step);
    }
  }

  return jacobian;
}

bool psd2(const std::array<std::array<double, 2>, 2> & covariance)
{
  const double a = covariance[0][0];
  const double b = covariance[0][1];
  const double d = covariance[1][1];
  if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(d)) return false;
  if (std::abs(covariance[0][1] - covariance[1][0]) > 1e-9) return false;
  return a >= -1e-9 && d >= -1e-9 && a * d - b * b >= -1e-9;
}

}  // namespace

int main()
{
  const std::string config = solver_config_path();
  Solver solver(config);
  const IndependentModel model = IndependentModel::load(config);

  const auto roi = make_roi_config();
  const auto frame = make_frame(1);
  auto snapshot = make_snapshot();

  // 给状态 P 一个非平凡但合法的对角协方差，并加入少量相关项。
  for (std::size_t i = 0; i < core::state_dimension; ++i) {
    snapshot.covariance[i][i] = 0.005 + 0.001 * static_cast<double>(i);
  }
  snapshot.covariance[0][1] = snapshot.covariance[1][0] = 0.0002;
  snapshot.covariance[2][3] = snapshot.covariance[3][2] = 0.0001;

  const auto projection = roi::project_candidate_armors(snapshot, solver, frame, roi);
  check(projection.reason == roi::Reason::none, "the synthetic projection succeeds");

  std::size_t support_count = 0;
  for (const auto & candidate : projection.candidates) {
    support_count += candidate.support_points.size();
  }
  check(support_count > 0, "there are support points to compare");

  auto uncertainty = make_uncertainty_config();
  uncertainty.model = roi::BoundaryModel::calibrated_linearized;
  uncertainty.sigma_multiplier = 1.0;
  uncertainty.minimum_model_margin_px = 0.0;

  roi::ProjectionErrorBudget errors;
  errors.evidence_key = "synthetic_pose_covariance_v1";
  errors.joint_error_model_validated = true;
  errors.camera_pose_covariance = std::array<std::array<double, 6>, 6>{};
  (*errors.camera_pose_covariance)[0][0] = 2e-6;
  (*errors.camera_pose_covariance)[1][1] = 1e-6;
  (*errors.camera_pose_covariance)[2][2] = 3e-6;
  (*errors.camera_pose_covariance)[3][3] = 1e-4;
  (*errors.camera_pose_covariance)[4][4] = 2e-4;
  (*errors.camera_pose_covariance)[5][5] = 1e-4;
  // 时间协方差显式为 0：完整模型成立，但主对照只比较状态/姿态两项。
  errors.image_time_variance_s2 = 0.0;
  errors.bounded_time_error = core::Seconds{0.001};

  const auto assessment = roi::assess_projection_uncertainty(
    snapshot, solver, frame, projection, errors, uncertainty);

  check(assessment.reason == roi::Reason::none, "calibrated assessment succeeds");
  check(
    assessment.probability_coverage_supported,
    "a validated joint model in calibrated mode may claim coverage");
  check(
    assessment.supports.size() == support_count,
    "every support point has an assessed covariance");

  const auto independent = numeric_jacobian(model, snapshot, frame);
  check(
    independent.state.size() == support_count && independent.pose.size() == support_count,
    "the independent jacobian has one row per support point");

  Eigen::Matrix<double, 11, 11> state_covariance;
  for (int i = 0; i < 11; ++i) {
    for (int j = 0; j < 11; ++j) state_covariance(i, j) = snapshot.covariance[i][j];
  }
  Eigen::Matrix<double, 6, 6> pose_covariance;
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j < 6; ++j) pose_covariance(i, j) = (*errors.camera_pose_covariance)[i][j];
  }

  double maximum_difference = 0.0;
  std::size_t compared = 0;
  for (std::size_t index = 0; index < assessment.supports.size() && index < support_count;
       ++index) {
    const auto & support = assessment.supports[index];
    check(support.covariance_px2.has_value(), "calibrated support carries a covariance");
    if (!support.covariance_px2.has_value()) continue;

    check(psd2(*support.covariance_px2), "the pixel covariance is finite and PSD");
    check(
      support.covariance_px2->at(0).at(0) >= 0.0 &&
        support.covariance_px2->at(1).at(1) >= 0.0,
      "the pixel covariance has non-negative diagonal");

    Eigen::Matrix<double, 2, 11> H_state;
    Eigen::Matrix<double, 2, 6> H_pose;
    for (int row = 0; row < 2; ++row) {
      for (int col = 0; col < 11; ++col) {
        H_state(row, col) = independent.state[index][static_cast<std::size_t>(col * 2 + row)];
      }
      for (int col = 0; col < 6; ++col) {
        H_pose(row, col) = independent.pose[index][static_cast<std::size_t>(col * 2 + row)];
      }
    }

    const Eigen::Matrix2d expected =
      H_state * state_covariance * H_state.transpose() +
      H_pose * pose_covariance * H_pose.transpose();

    for (int row = 0; row < 2; ++row) {
      for (int col = 0; col < 2; ++col) {
        const double difference =
          std::abs(expected(row, col) - support.covariance_px2->at(row).at(col));
        maximum_difference = std::max(maximum_difference, difference);
        ++compared;
      }
    }
  }

  check(compared > 0, "there is at least one covariance entry to compare");
  check(
    maximum_difference < 1e-4,
    "the propagated pixel covariance matches the independent numeric reference; max diff=" +
      std::to_string(maximum_difference));

  std::printf("1) absolute floor is independent of the calibrated covariance\n");
  {
    auto floored = uncertainty;
    floored.minimum_model_margin_px = 5.0;
    const auto floored_assessment = roi::assess_projection_uncertainty(
      snapshot, solver, frame, projection, errors, floored);
    check(floored_assessment.reason == roi::Reason::none, "the floored assessment succeeds");
    for (const auto & support : floored_assessment.supports) {
      check(
        support.conservative_margin_px >= 5.0 - 1e-12,
        "the configured floor is present even with a calibrated covariance");
    }
  }

  std::printf("2) unvalidated pose covariance is not used as a probability model\n");
  {
    auto unvalidated = errors;
    unvalidated.joint_error_model_validated = false;
    const auto unvalidated_assessment = roi::assess_projection_uncertainty(
      snapshot, solver, frame, projection, unvalidated, uncertainty);
    check(unvalidated_assessment.reason == roi::Reason::none, "assessment still succeeds");
    check(
      !unvalidated_assessment.probability_coverage_supported,
      "unvalidated pose covariance cannot claim probability coverage");
    for (const auto & support : unvalidated_assessment.supports) {
      check(
        !support.covariance_px2.has_value(),
        "unvalidated pose covariance is not silently used");
    }
    check(
      unvalidated_assessment.error_model_key.find("unvalidated") != std::string::npos,
      "the evidence key records that the pose model is unvalidated");
  }

  std::printf("2b) a partial covariance model never claims probability coverage\n");
  {
    auto no_time_covariance = errors;
    no_time_covariance.image_time_variance_s2.reset();
    no_time_covariance.bounded_time_error = core::Seconds{0.001};
    const auto no_time = roi::assess_projection_uncertainty(
      snapshot, solver, frame, projection, no_time_covariance, uncertainty);
    check(no_time.reason == roi::Reason::none, "a bounded-only time error still assesses");
    check(
      !no_time.probability_coverage_supported,
      "a bounded time error without a time covariance is not a probability model");
    for (const auto & support : no_time.supports) {
      check(
        !support.covariance_px2.has_value(),
        "no time covariance means no claimed pixel covariance");
    }

    auto no_camera_covariance = errors;
    no_camera_covariance.camera_pose_covariance.reset();
    no_camera_covariance.bounded_pose_angle_rad = 0.001;
    const auto no_pose = roi::assess_projection_uncertainty(
      snapshot, solver, frame, projection, no_camera_covariance, uncertainty);
    check(
      !no_pose.probability_coverage_supported,
      "a bounded pose angle without a pose covariance is not a probability model");
  }

  std::printf("3) time variance adds a finite, isotropic inflation\n");
  {
    auto with_time = errors;
    with_time.image_time_variance_s2 = 4e-6;
    const auto time_assessment = roi::assess_projection_uncertainty(
      snapshot, solver, frame, projection, with_time, uncertainty);
    check(time_assessment.reason == roi::Reason::none, "time variance assessment succeeds");
    for (std::size_t i = 0; i < time_assessment.supports.size(); ++i) {
      const auto & support = time_assessment.supports[i];
      check(support.covariance_px2.has_value(), "time variance yields a covariance");
      if (!support.covariance_px2.has_value()) continue;
      check(psd2(*support.covariance_px2), "the time-inflated covariance is PSD");
      if (i < assessment.supports.size() && assessment.supports[i].covariance_px2.has_value()) {
        check(
          support.covariance_px2->at(0).at(0) >=
            assessment.supports[i].covariance_px2->at(0).at(0) - 1e-12,
          "time inflation does not reduce the x variance");
        check(
          support.covariance_px2->at(1).at(1) >=
            assessment.supports[i].covariance_px2->at(1).at(1) - 1e-12,
          "time inflation does not reduce the y variance");
      }
    }
  }

  std::printf("4) support coordinates are finite and inside the image domain\n");
  {
    for (const auto & candidate : projection.candidates) {
      for (const auto & point : candidate.support_points) {
        check(
          std::isfinite(point.x) && std::isfinite(point.y),
          "support coordinates are finite");
        check(
          point.x >= 0 && point.x <= frame.original_size.width && point.y >= 0 &&
            point.y <= frame.original_size.height,
          "support coordinates stay inside the original image");
      }
    }
  }

  std::printf("checks=%d failures=%d\n", checks(), failures());
  return failures() == 0 ? 0 : 1;
}
