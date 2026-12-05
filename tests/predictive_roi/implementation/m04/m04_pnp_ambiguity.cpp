// M04 主责验收：g0_pnp_failure_and_ambiguity
//
// 完成判定："PnP失败/双解/正深度"、"已知姿态投影可复现"。
//
// 方法：用**独立的** OpenCV 投影生成合成图像点（已知真值位姿），
// 再交给被测的 solve_observations_checked 求解，与真值比对。
// 合成屏是虚构的，不能据此确认新屏结构。

#include <cmath>
#include <cstdio>
#include <string>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include "tasks/auto_aim/core/geometry.hpp"
#include "tasks/auto_aim/observation/association.hpp"
#include "tasks/auto_aim/solver.hpp"

namespace
{
int g_failures = 0;
int g_checks = 0;

void check(bool condition, const std::string & message)
{
  ++g_checks;
  if (!condition) {
    ++g_failures;
    std::fprintf(stderr, "FAIL %s\n", message.c_str());
  }
}

using namespace auto_aim;
using auto_aim::core::ArmorGeometry;
using auto_aim::core::GeometryContext;
using auto_aim::core::GeometryEvidence;
using auto_aim::core::ObjectFeaturePoint;

constexpr const char * kConfigPath = M04_REPOSITORY_ROOT "/configs/standard3.yaml";

// 虚构的合成屏：135mm 宽 × 56mm 高。
std::vector<cv::Point3f> synthetic_object_points()
{
  return {
    {0.0f, 0.0675f, 0.028f},
    {0.0f, -0.0675f, 0.028f},
    {0.0f, -0.0675f, -0.028f},
    {0.0f, 0.0675f, -0.028f}};
}

ArmorGeometry synthetic_geometry()
{
  ArmorGeometry g;
  const auto points = synthetic_object_points();
  for (std::size_t i = 0; i < points.size(); ++i) {
    g.pnp_object_points.push_back(
      {static_cast<core::GeometryPointId>(i), {points[i].x, points[i].y, points[i].z}});
  }
  g.roi_support_points_m = {{0, 0.0675, 0.028}, {0, -0.0675, 0.028}};
  g.pitch_rad = 15.0 * M_PI / 180.0;
  g.evidence = GeometryEvidence::confirmed;
  g.compatible_observation.weights_key = "synthetic_w";
  g.compatible_observation.keypoint_definition_key = "synthetic_k";
  g.definition_key = "synthetic_def";
  g.class_mapping_key = "armor_properties_v1";  // 类别映射必须声明，否则无法解释类别 ID
  g.armor_name = "three";
  g.armor_type = "small";
  return g;
}

core::ObservationDefinition synthetic_definition()
{
  core::ObservationDefinition d;
  d.weights_key = "synthetic_w";
  d.keypoint_definition_key = "synthetic_k";
  return d;
}

GeometryContext synthetic_context()
{
  GeometryContext c;
  c.policy = core::GeometryPolicy::require_confirmed;
  c.use = core::GeometryUse::deployment;
  c.catalog.revision = "synthetic-rev";
  c.catalog.definitions = {synthetic_geometry()};
  return c;
}

// 用独立投影生成图像点。这是期望值的来源，不是被测函数。
std::vector<cv::Point2f> project_truth(
  const cv::Mat & K, const cv::Mat & D, const cv::Vec3d & rvec, const cv::Vec3d & tvec)
{
  std::vector<cv::Point2f> out;
  cv::projectPoints(synthetic_object_points(), rvec, tvec, K, D, out);
  return out;
}

observation::ImageDetection make_detection(
  std::uint64_t id, const std::vector<cv::Point2f> & corners)
{
  observation::ImageDetection d;
  d.id = id;
  d.confidence = 0.9;
  d.classes.color_id = 0;
  d.classes.mapping_key = "armor_properties_v1"; // explicit synthetic interpreter identity
  d.classes.number_id = 3;  // -> three/small，与资产声明一致
  for (int i = 0; i < 4; ++i) {
    d.geometry.corners[i] = core::PixelPoint{corners[i].x, corners[i].y};
  }
  return d;
}

observation::ObservationBatch make_batch(
  const core::FrameContext & frame, const std::vector<observation::ImageDetection> & detections)
{
  observation::ObservationBatch b;
  b.frame = frame;
  b.definition = synthetic_definition();
  b.observations = detections;
  return b;
}

core::FrameContext identity_frame()
{
  core::FrameContext f;
  f.key = core::FrameKey{1, 1};
  f.original_size = core::ImageSize{1280, 1024};
  f.pose.q_imubody_to_imuabs_wxyz = {1, 0, 0, 0};  // 单位姿态：世界系 = 云台系
  f.pose.quality = core::PoseQuality::verified;
  return f;
}

}  // namespace

int main()
{
  Solver solver(kConfigPath);

  // 从 Solver 无法直接读 K，但测试需要它来独立投影。
  // 这里直接从同一配置文件读取，保持"期望值不来自被测函数"。
  // 标定数值取自 configs/standard3.yaml 的字面量副本（测试侧独立持有，
  // 不由 Solver 导出），这样期望值不依赖被测实现。
  const cv::Mat K = (cv::Mat_<double>(3, 3) << 1785.4881526822305, 0, 672.4806478241826, 0,
       1785.026019470562, 559.89603224794314, 0, 0, 1);
  const cv::Mat D = (cv::Mat_<double>(1, 5) << -0.076005079619881746, 0.11182817466388446,
       0.0005362204787722057, -0.0027546300984895122, 0);

  // 相机光轴方向由标定决定：它是 R_camera2gimbal 的第 3 列（相机 +Z 在云台系中的指向）。
  // 目标必须沿该方向放置，否则"正前方"的假设与真实几何不符。
  // standard3.yaml 的外参（测试侧字面量副本，不由 Solver 导出）。
  // 世界点 t 与相机点 c 的关系：c = R_cg^T (t - t_cg)
  // 因此"相机系 (0,0,d)"对应的世界点 = R_cg * (0,0,d) + t_cg。
  // 忽略平移项会把目标放到相机侧后方，得到无意义的投影。
  const cv::Matx33d R_cg(
    -0.027182119030230909, -0.12616154330853446, 0.99163723074269183,
    -0.99949106557517331, 0.019998323121329122, -0.024853106601381177,
    -0.016695575474690555, -0.99180811252093692, -0.12664093215554434);
  const cv::Vec3d t_cg(0.13160669975045827, 0.10377721766577375, 0.024908271912914642);

  const auto world_at_camera_axis = [&R_cg, &t_cg](double depth) {
    return cv::Vec3d(
      R_cg(0, 2) * depth + t_cg[0], R_cg(1, 2) * depth + t_cg[1], R_cg(2, 2) * depth + t_cg[2]);
  };

  // 两个坐标系不能混用：
  //   project_truth() 是**相机系**投影，它的 tvec 就是相机系坐标；
  //   solver 输出/输入的是**世界系**位姿。
  // 目标在相机系 (0,0,2) ⇔ 世界系 world_at_camera_axis(2.0)。
  const cv::Vec3d forward = world_at_camera_axis(2.0);

  const cv::Vec3d rvec(0, 0, 0);
  const cv::Vec3d tvec(0, 0, 2.0);   // 相机系：目标在正前方 2m
  const auto truth = project_truth(K, D, rvec, tvec);

  // -------------------------------------------------------------------
  // 1. 已知姿态投影可复现：解出的距离接近 2m
  // -------------------------------------------------------------------
  std::printf("1) a known pose is recovered from synthetic projections\n");
  {
    const auto frame = identity_frame();
    const auto batch = make_batch(frame, {make_detection(1, truth)});
    const auto result = solver.solve_observations_checked(batch, synthetic_context());

    check(!result.hypotheses.empty(), "a valid synthetic detection must yield a pose");
    check(result.rejected.empty(), "it must not be rejected");

    if (!result.hypotheses.empty()) {
      const auto & h = result.hypotheses.front();
      // 相机 z 深度应接近 2m。
      check(
        std::abs(h.translation_camera_m[2] - 2.0) < 1e-3,
        "camera z must be ~2m, got " + std::to_string(h.translation_camera_m[2]));
      // 重投影误差应接近 0（无噪声合成）。
      // 无噪声合成输入下，残差只来自 IPPE 的数值收敛，量级约 1e-4 px。
      // 阈值取 0.01 px：既能证明"几乎精确"，又不会因为浮点噪声误报。
      check(
        h.reprojection_error_px < 0.01,
        "reprojection error must be ~0 for noise-free synthetic input, got " +
          std::to_string(h.reprojection_error_px));
      // 最小角点深度必须为正。
      check(h.minimum_corner_depth_m > 0, "minimum corner depth must be positive");
      // measurement[2] 是**世界系原点**到目标的距离，不是相机到目标的距离。
      // 相机光心相对世界原点有 t_camera2gimbal 的偏移，所以它略大于 2m。
      const double expected_world_distance = std::sqrt(
        forward[0] * forward[0] + forward[1] * forward[1] + forward[2] * forward[2]);
      check(
        std::abs(h.measurement[2] - expected_world_distance) < 1e-2,
        "measured distance must equal the world-origin distance " +
          std::to_string(expected_world_distance) + ", got " + std::to_string(h.measurement[2]));
      check(h.geometry_key == "synthetic_def", "the geometry key must be bound");
    }
  }

  // -------------------------------------------------------------------
  // 2. 未知物点：绝不调用 PnP（拒绝且无假设）
  // -------------------------------------------------------------------
  std::printf("2) unknown geometry never produces a pose\n");
  {
    const auto frame = identity_frame();
    const auto batch = make_batch(frame, {make_detection(1, truth)});

    GeometryContext empty;
    empty.catalog.revision = "rev-empty";

    const auto result = solver.solve_observations_checked(batch, empty);
    check(result.hypotheses.empty(), "an empty catalog must produce no PoseHypothesis");
    check(!result.rejected.empty(), "the observation must be reported as rejected");
    if (!result.rejected.empty()) {
      check(
        result.rejected.front().observation_id == 1, "the rejection must name the observation");
      check(
        result.rejected.front().reason == observation::Rejection::geometry_unconfirmed,
        "the reason must be geometry_unconfirmed");
    }
  }

  // -------------------------------------------------------------------
  // 3. 点序/点数错误：拒绝，不硬解
  // -------------------------------------------------------------------
  std::printf("3) mismatched point counts are rejected\n");
  {
    const auto frame = identity_frame();
    auto d = make_detection(5, truth);
    // 只给 3 个点（几何资产是 4 点）。
    d.geometry.corners[3] = d.geometry.corners[2];

    observation::ImageDetection three_point = d;
    // 通过清空第四个点无法做到（数组固定 4），改为验证点数不匹配的资产。
    GeometryContext c = synthetic_context();
    auto g = synthetic_geometry();
    g.pnp_object_points.pop_back();  // 资产 3 点，检测 4 点
    c.catalog.definitions = {g};

    const auto result = solver.solve_observations_checked(make_batch(frame, {d}), c);
    check(result.hypotheses.empty(), "a point-count mismatch must not yield a pose");
    check(!result.rejected.empty(), "it must be reported");
  }

  // -------------------------------------------------------------------
  // 4. 负深度：相机背后的点被拒绝
  // -------------------------------------------------------------------
  std::printf("4) camera-behind points are handled honestly\n");
  {
    const auto frame = identity_frame();
    // 相机系 (0,0,-2)：物点在相机背后。它的投影像素与 (0,0,+2) 完全相同，
    // 因为透视投影把 z 和 -z 映射到同一像素——单张图像**无法**区分正负深度。
    // 因此这里不能要求"必须拒绝"；真正可验证的是：解出的深度必须为正，
    // 且重投影自洽，不能输出一个 z<0 的伪位姿。
    const cv::Vec3d behind(0, 0, -2.0);
    const auto behind_pixels = project_truth(K, D, rvec, behind);

    const auto batch = make_batch(frame, {make_detection(2, behind_pixels)});
    const auto result = solver.solve_observations_checked(batch, synthetic_context());

    for (const auto & h : result.hypotheses) {
      check(
        h.minimum_corner_depth_m > 0,
        "every accepted hypothesis must have strictly positive corner depth");
      check(
        h.translation_camera_m[2] > 0,
        "the returned translation must be in front of the camera");
    }
    if (result.hypotheses.empty()) {
      check(!result.rejected.empty(), "if nothing is accepted it must be reported");
    } else {
      // 镜像解在几何上自洽（它确实是这组像素的一个合法解释）。
      check(
        result.rejected.empty(), "a self-consistent mirror interpretation is not an error");
      // 但我们的位姿约定必须仍是正深度——这是硬约束。
      check(result.hypotheses[0].minimum_corner_depth_m > 0, "depth stays positive");
    }
  }

  // -------------------------------------------------------------------
  // 5. 退化输入（四点共线）：不产生可用位姿，不崩溃
  // -------------------------------------------------------------------
  std::printf("5) degenerate (collinear) input does not fabricate a pose\n");
  {
    const auto frame = identity_frame();
    std::vector<cv::Point2f> collinear = {
      {100, 500}, {200, 500}, {300, 500}, {400, 500}};

    const auto batch = make_batch(frame, {make_detection(3, collinear)});
    const auto result = solver.solve_observations_checked(batch, synthetic_context());

    // 共线点无法确定位姿；可以拒绝，也可以给出解但重投影必然很差。
    // 关键是：不能声称这是可靠观测。
    if (!result.hypotheses.empty()) {
      const auto & h = result.hypotheses.front();
      check(
        h.reprojection_error_px > 1.0 || h.minimum_corner_depth_m <= 0,
        "a collinear solution must not look like a clean fit");
    } else {
      check(!result.rejected.empty(), "or it must be explicitly rejected");
    }
  }

  // -------------------------------------------------------------------
  // 6. 非有限角点：拒绝
  // -------------------------------------------------------------------
  std::printf("6) non-finite corners are rejected\n");
  {
    const auto frame = identity_frame();
    auto d = make_detection(4, truth);
    d.geometry.corners[1].x = std::nan("");

    const auto result =
      solver.solve_observations_checked(make_batch(frame, {d}), synthetic_context());
    check(result.hypotheses.empty(), "NaN corners must not produce a pose");
    check(!result.rejected.empty(), "it must be reported");
    if (!result.rejected.empty()) {
      check(
        result.rejected.front().reason == observation::Rejection::invalid_geometry,
        "the reason must be invalid_geometry");
    }
  }

  // -------------------------------------------------------------------
  // 7. reproject_armor_checked：支撑点可复现
  // -------------------------------------------------------------------
  std::printf("7) reproject_armor_checked reproduces a known pose\n");
  {
    const auto frame = identity_frame();
    const auto geometry = synthetic_geometry();

    roi::ArmorPose armor;
    armor.model_index = 0;
    // 沿光轴 2m，yaw=0，pitch=15°（与资产倾角一致）。
    armor.center_world_m = {forward[0], forward[1], forward[2]};
    armor.yaw_rad = 0.0;

    const auto projected = solver.reproject_armor_checked(armor, geometry, frame, 0.1);
    check(projected.has_value(), "a valid pose must reproject");
    if (projected.has_value()) {
      check(
        projected->support_points.size() == geometry.roi_support_points_m.size(),
        "every support point must be projected");
      check(
        projected->camera_depth_m.size() == geometry.roi_support_points_m.size(),
        "every point must report its depth");
      for (double z : projected->camera_depth_m) {
        check(z > 0.1, "all depths must exceed min_depth_m");
      }
      check(projected->geometry_key == "synthetic_def", "geometry key must be attached");
    }

    // 深度下限过高 → 拒绝
    {
      const auto too_far = solver.reproject_armor_checked(armor, geometry, frame, 5.0);
      check(
        !too_far.has_value(),
        "a pose shallower than min_depth_m must be rejected, not silently clamped");
    }
    // 相机背后 → 拒绝
    {
      roi::ArmorPose behind;
      const auto back = world_at_camera_axis(-2.0);
      behind.center_world_m = {back[0], back[1], back[2]};
      behind.yaw_rad = 0.0;
      const auto r = solver.reproject_armor_checked(behind, geometry, frame, 0.1);
      check(!r.has_value(), "a pose behind the camera must be rejected");
    }
    // 非有限位姿 → 拒绝
    {
      roi::ArmorPose bad;
      bad.center_world_m = {std::nan(""), 0.0, 0.0};
      bad.yaw_rad = 0.0;
      const auto r = solver.reproject_armor_checked(bad, geometry, frame, 0.1);
      check(!r.has_value(), "a non-finite pose must be rejected");
    }
    // 缺支撑点 → 拒绝
    {
      auto g = synthetic_geometry();
      g.roi_support_points_m.clear();
      const auto r = solver.reproject_armor_checked(armor, g, frame, 0.1);
      check(!r.has_value(), "without support points there is nothing to project");
    }
    // 缺倾角 → 拒绝（不猜安装姿态）
    {
      auto g = synthetic_geometry();
      g.pitch_rad.reset();
      const auto r = solver.reproject_armor_checked(armor, g, frame, 0.1);
      check(!r.has_value(), "an unknown pitch must not be guessed for projection");
    }
  }

  // -------------------------------------------------------------------
  // 8. reproject 不改动 Solver 的全局姿态（只读本帧快照）
  // -------------------------------------------------------------------
  std::printf("8) checked reprojection does not mutate solver state\n");
  {
    const auto before = solver.R_gimbal2world();

    core::FrameContext frame = identity_frame();
    // 给一个明显非单位的本帧姿态。
    const double half = 30.0 * M_PI / 180.0 / 2.0;
    frame.pose.q_imubody_to_imuabs_wxyz = {std::cos(half), 0, 0, std::sin(half)};

    roi::ArmorPose armor;
    armor.center_world_m = {forward[0], forward[1], forward[2]};
    armor.yaw_rad = 0.0;
    (void)solver.reproject_armor_checked(armor, synthetic_geometry(), frame, 0.1);

    const auto after = solver.R_gimbal2world();
    check(
      (before - after).norm() < 1e-15,
      "the checked path must read the frame pose without mutating R_gimbal2world_");
  }

  std::printf("m04_pnp_ambiguity: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
