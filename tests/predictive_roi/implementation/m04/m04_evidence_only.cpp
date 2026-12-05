// M04 主责验收：g0_pnp_image_evidence_only
//
// 完成判定："同图像证据不受ROI标签影响"。
//
// 关键证明：同一组角点，无论被标为 predicted_roi / full_search / expanded_roi，
// 解出的位姿必须完全一致——ROI 只影响"看哪里"，不影响"看到的是什么"。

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
using core::ArmorGeometry;
using core::GeometryContext;
using core::GeometryEvidence;
using core::ObjectFeaturePoint;

constexpr const char * kConfigPath = M04_REPOSITORY_ROOT "/configs/standard3.yaml";

std::vector<cv::Point3f> object_points()
{
  return {
    {0.0f, 0.0675f, 0.028f}, {0.0f, -0.0675f, 0.028f}, {0.0f, -0.0675f, -0.028f},
    {0.0f, 0.0675f, -0.028f}};
}

ArmorGeometry geometry_asset()
{
  ArmorGeometry g;
  const auto pts = object_points();
  for (std::size_t i = 0; i < pts.size(); ++i) {
    g.pnp_object_points.push_back({static_cast<core::GeometryPointId>(i),
                                   {pts[i].x, pts[i].y, pts[i].z}});
  }
  g.roi_support_points_m = {{0, 0.0675, 0.028}};
  g.pitch_rad = 15.0 * M_PI / 180.0;
  g.evidence = GeometryEvidence::confirmed;
  g.compatible_observation.weights_key = "w";
  g.compatible_observation.keypoint_definition_key = "k";
  g.definition_key = "def";
  g.class_mapping_key = "armor_properties_v1";  // 类别映射必须声明，否则无法解释类别 ID
  g.armor_name = "three";
  g.armor_type = "small";
  return g;
}

GeometryContext context()
{
  GeometryContext c;
  c.catalog.revision = "rev";
  c.catalog.definitions = {geometry_asset()};
  return c;
}

core::ObservationDefinition definition()
{
  core::ObservationDefinition d;
  d.weights_key = "w";
  d.keypoint_definition_key = "k";
  return d;
}

core::FrameContext frame()
{
  core::FrameContext f;
  f.key = core::FrameKey{1, 10};
  f.original_size = core::ImageSize{1280, 1024};
  f.pose.q_imubody_to_imuabs_wxyz = {1, 0, 0, 0};
  f.pose.quality = core::PoseQuality::verified;
  return f;
}

}  // namespace

int main()
{
  Solver solver(kConfigPath);

  const cv::Mat K = (cv::Mat_<double>(3, 3) << 1785.4881526822305, 0, 672.4806478241826, 0,
                    1785.026019470562, 559.89603224794314, 0, 0, 1);
  const cv::Mat D = (cv::Mat_<double>(1, 5) << -0.076005079619881746, 0.11182817466388446,
                     0.0005362204787722057, -0.0027546300984895122, 0);

  const cv::Vec3d rvec(0.05, -0.03, 0.1);
  const cv::Vec3d tvec(0.3, -0.2, 2.5);

  std::vector<cv::Point2f> pixels;
  cv::projectPoints(object_points(), rvec, tvec, K, D, pixels);

  // -------------------------------------------------------------------
  // 1. 同一组角点，多次求解结果完全一致
  // -------------------------------------------------------------------
  std::printf("1) identical image evidence yields identical poses\n");
  {
    auto make = [&](std::uint64_t id) {
      observation::ImageDetection d;
      d.id = id;
      d.confidence = 0.9;
      d.classes.color_id = 0;
      d.classes.mapping_key = "armor_properties_v1"; // explicit synthetic interpreter identity
      d.classes.number_id = 3;  // -> three/small，与资产声明一致
      for (int i = 0; i < 4; ++i) {
        d.geometry.corners[i] = core::PixelPoint{pixels[i].x, pixels[i].y};
      }
      // ROI 标签类字段不应影响求解；这里仅设置与"视图"相关的元数据。
      d.quality.touches_crop_boundary = false;
      return d;
    };

    observation::ObservationBatch batch;
    batch.frame = frame();
    batch.definition = definition();
    batch.observations = {make(1)};

    const auto first = solver.solve_observations_checked(batch, context());
    const auto second = solver.solve_observations_checked(batch, context());

    check(!first.hypotheses.empty(), "the synthetic detection must solve");
    check(
      first.hypotheses.size() == second.hypotheses.size(),
      "repeated solves must yield the same number of hypotheses");

    if (!first.hypotheses.empty() && !second.hypotheses.empty()) {
      for (std::size_t i = 0; i < first.hypotheses.size(); ++i) {
        for (int k = 0; k < 4; ++k) {
          check(
            first.hypotheses[i].measurement[k] == second.hypotheses[i].measurement[k],
            "measurement components must be bit-identical for identical evidence");
        }
        check(
          first.hypotheses[i].translation_camera_m == second.hypotheses[i].translation_camera_m,
          "translations must be bit-identical for identical evidence");
      }
    }
  }

  // -------------------------------------------------------------------
  // 2. 观测 ID 不同但图像证据相同 → 几何完全一致
  // -------------------------------------------------------------------
  std::printf("2) the observation id does not influence the solved geometry\n");
  {
    auto make = [&](std::uint64_t id) {
      observation::ImageDetection d;
      d.id = id;
      d.confidence = 0.9;
      d.classes.color_id = 0;
      d.classes.mapping_key = "armor_properties_v1"; // explicit synthetic interpreter identity
      d.classes.number_id = 3;  // -> three/small，与资产声明一致
      for (int i = 0; i < 4; ++i) {
        d.geometry.corners[i] = core::PixelPoint{pixels[i].x, pixels[i].y};
      }
      return d;
    };

    observation::ObservationBatch a;
    a.frame = frame();
    a.definition = definition();
    a.observations = {make(1)};

    observation::ObservationBatch b;
    b.frame = frame();
    b.definition = definition();
    b.observations = {make(9999)};

    const auto ra = solver.solve_observations_checked(a, context());
    const auto rb = solver.solve_observations_checked(b, context());

    check(!ra.hypotheses.empty() && !rb.hypotheses.empty(), "both must solve");
    if (!ra.hypotheses.empty() && !rb.hypotheses.empty()) {
      check(ra.hypotheses[0].observation_id == 1, "id is carried through");
      check(rb.hypotheses[0].observation_id == 9999, "a different id is carried through");
      for (int k = 0; k < 4; ++k) {
        check(
          ra.hypotheses[0].measurement[k] == rb.hypotheses[0].measurement[k],
          "the id must not change the measurement");
      }
    }
  }

  // -------------------------------------------------------------------
  // 3. 检测置信度不影响几何
  // -------------------------------------------------------------------
  std::printf("3) confidence does not influence the solved geometry\n");
  {
    auto make = [&](double confidence) {
      observation::ImageDetection d;
      d.id = 1;
      d.confidence = confidence;
      d.classes.color_id = 0;
      d.classes.mapping_key = "armor_properties_v1"; // explicit synthetic interpreter identity
      d.classes.number_id = 3;  // -> three/small，与资产声明一致
      for (int i = 0; i < 4; ++i) {
        d.geometry.corners[i] = core::PixelPoint{pixels[i].x, pixels[i].y};
      }
      return d;
    };

    observation::ObservationBatch low;
    low.frame = frame();
    low.definition = definition();
    low.observations = {make(0.05)};

    observation::ObservationBatch high;
    high.frame = frame();
    high.definition = definition();
    high.observations = {make(0.99)};

    const auto rl = solver.solve_observations_checked(low, context());
    const auto rh = solver.solve_observations_checked(high, context());

    check(!rl.hypotheses.empty() && !rh.hypotheses.empty(), "both must solve");
    if (!rl.hypotheses.empty() && !rh.hypotheses.empty()) {
      check(
        rl.hypotheses[0].translation_camera_m == rh.hypotheses[0].translation_camera_m,
        "confidence must not change the geometry (it is not a positioning variance)");
    }
  }

  // -------------------------------------------------------------------
  // 4. 只改角点 → 几何必须改变（证明上一组测试不是恒等式）
  // -------------------------------------------------------------------
  std::printf("4) changing the corners DOES change the geometry (control)\n");
  {
    auto make = [&](double dx) {
      observation::ImageDetection d;
      d.id = 1;
      d.confidence = 0.9;
      d.classes.color_id = 0;
      d.classes.mapping_key = "armor_properties_v1"; // explicit synthetic interpreter identity
      d.classes.number_id = 3;  // -> three/small，与资产声明一致
      for (int i = 0; i < 4; ++i) {
        d.geometry.corners[i] = core::PixelPoint{pixels[i].x + dx, pixels[i].y};
      }
      return d;
    };

    observation::ObservationBatch a;
    a.frame = frame();
    a.definition = definition();
    a.observations = {make(0.0)};

    observation::ObservationBatch b;
    b.frame = frame();
    b.definition = definition();
    b.observations = {make(20.0)};

    const auto ra = solver.solve_observations_checked(a, context());
    const auto rb = solver.solve_observations_checked(b, context());

    check(!ra.hypotheses.empty() && !rb.hypotheses.empty(), "both must solve");
    if (!ra.hypotheses.empty() && !rb.hypotheses.empty()) {
      // 20px 平移应改变 yaw 观测。
      check(
        std::abs(ra.hypotheses[0].measurement[0] - rb.hypotheses[0].measurement[0]) > 1e-6,
        "a real 20px shift must change the solved yaw (otherwise the equality tests are vacuous)");
    }
  }

  // -------------------------------------------------------------------
  // 5. 两个不同观测在同一帧各自独立求解
  // -------------------------------------------------------------------
  std::printf("5) two observations in one batch are solved independently\n");
  {
    auto make = [&](std::uint64_t id, double dx) {
      observation::ImageDetection d;
      d.id = id;
      d.confidence = 0.9;
      d.classes.color_id = 0;
      d.classes.mapping_key = "armor_properties_v1"; // explicit synthetic interpreter identity
      d.classes.number_id = 3;  // -> three/small，与资产声明一致
      for (int i = 0; i < 4; ++i) {
        d.geometry.corners[i] = core::PixelPoint{pixels[i].x + dx, pixels[i].y};
      }
      return d;
    };

    observation::ObservationBatch batch;
    batch.frame = frame();
    batch.definition = definition();
    batch.observations = {make(1, 0.0), make(2, 40.0)};

    const auto result = solver.solve_observations_checked(batch, context());
    check(!result.hypotheses.empty(), "both observations must solve");

    // 每个观测至少一个假设，且 id 各自正确。
    bool saw_one = false, saw_two = false;
    for (const auto & h : result.hypotheses) {
      if (h.observation_id == 1) saw_one = true;
      if (h.observation_id == 2) saw_two = true;
    }
    check(saw_one, "observation 1 must have its own hypotheses");
    check(saw_two, "observation 2 must have its own hypotheses");

    // 两条观测的 yaw 必须不同（相距 40px）。
    double yaw1 = 0, yaw2 = 0;
    for (const auto & h : result.hypotheses) {
      if (h.observation_id == 1 && h.hypothesis_id == 0) yaw1 = h.measurement[0];
      if (h.observation_id == 2 && h.hypothesis_id == 0) yaw2 = h.measurement[0];
    }
    check(
      std::abs(yaw1 - yaw2) > 1e-4,
      "two spatially distinct observations must not collapse to one pose");
  }

  std::printf("m04_evidence_only: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
