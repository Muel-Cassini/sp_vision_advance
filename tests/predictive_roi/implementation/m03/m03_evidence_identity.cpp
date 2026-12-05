// M03 主责验收：g3_refinement_evidence_identity
//
// 测试计划原文：
//   "v5/v11对应输出、过滤重排、角点修正；按ID连接最终几何/类别/原始角点，
//    不能按列表位置；框/中心/norm一致"
//
// 关键证明：即使检测被过滤或重排，最终 Armor 的 observation_id 仍指向
// 它自己的原始证据，而不是跑到别的检测上。

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "tasks/auto_aim/roi/transform.hpp"

namespace
{
int g_failures = 0;
int g_checks = 0;

void check(bool condition, const std::string & message)
{
  ++g_checks;
  if (!condition)
  {
    ++g_failures;
    std::fprintf(stderr, "FAIL %s\n", message.c_str());
  }
}

using auto_aim::core::CropRect;
using auto_aim::core::FrameContext;
using auto_aim::core::FrameKey;
using auto_aim::core::ImageSize;
using auto_aim::core::PixelPoint;
using auto_aim::roi::DetectionPlan;
using auto_aim::roi::NetworkDetection;
using auto_aim::roi::NetworkDetections;

NetworkDetection make_detection(
  auto_aim::observation::ObservationId id, double x, double y, int class_id, double confidence)
{
  NetworkDetection d;
  d.id = id;
  d.confidence = confidence;
  d.classes.encoding = auto_aim::observation::ScoreEncoding::probabilities;
  d.classes.class_id = class_id;
  d.geometry.corners = {
    PixelPoint{x, y}, PixelPoint{x + 30, y}, PixelPoint{x + 30, y + 20}, PixelPoint{x, y + 20}};
  d.geometry.box = auto_aim::core::PixelBox{x, y, 30, 20};
  d.geometry.center = PixelPoint{x + 15, y + 10};
  return d;
}

}  // namespace

int main()
{
  // -------------------------------------------------------------------
  // 1. ID 在恢复后保持稳定，不因重排而错位
  // -------------------------------------------------------------------
  std::printf("1) observation ids survive restore and reordering\n");
  {
    FrameContext frame;
    frame.key = FrameKey{2, 55};
    frame.original_size = ImageSize{1280, 960};

    DetectionPlan plan;
    plan.key = frame.key;
    plan.crop = CropRect{100, 100, 640, 480};
    plan.network_size = ImageSize{640, 640};

    const auto t = *auto_aim::roi::make_frame_transform(
                      frame, plan, ImageSize{640, 480}, std::array<int, 4>{0, 0, 0, 160})
                      .transform;

    NetworkDetections decoded;
    decoded.key = frame.key;
    // 故意给乱序 ID：17, 3, 42
    decoded.detections.push_back(make_detection(17, 10, 10, 1, 0.9));
    decoded.detections.push_back(make_detection(3, 100, 10, 2, 0.8));
    decoded.detections.push_back(make_detection(42, 200, 10, 4, 0.7));

    const auto restored = auto_aim::roi::restore_to_original(decoded, t);
    check(restored.detections.has_value(), "restore must succeed");
    if (restored.detections.has_value()) {
      const auto & out = restored.detections->detections;
      check(out.size() == 3, "all three detections must survive");
      check(out[0].id == 17 && out[1].id == 3 && out[2].id == 42,
        "ids must be preserved in source order, not renumbered by position");
    }
  }

  // -------------------------------------------------------------------
  // 2. 过滤后 ID 仍指向正确证据（核心断言）
  // -------------------------------------------------------------------
  std::printf("2) after filtering, each id still points at its own evidence\n");
  {
    FrameContext frame;
    frame.key = FrameKey{1, 1};
    frame.original_size = ImageSize{1000, 800};

    DetectionPlan plan;
    plan.key = frame.key;
    plan.crop = CropRect{0, 0, 500, 400};
    plan.network_size = ImageSize{640, 640};

    const auto t = *auto_aim::roi::make_frame_transform(
                      frame, plan, ImageSize{640, 512}, std::array<int, 4>{0, 0, 0, 128})
                      .transform;

    NetworkDetections decoded;
    decoded.key = frame.key;
    decoded.detections.push_back(make_detection(101, 50, 50, 1, 0.95));
    decoded.detections.push_back(make_detection(102, 150, 50, 2, 0.20));  // 会被过滤
    decoded.detections.push_back(make_detection(103, 250, 50, 3, 0.85));

    const auto restored = auto_aim::roi::restore_to_original(decoded, t);
    check(restored.detections.has_value(), "restore succeeds");

    if (restored.detections.has_value()) {
      // 模拟下游过滤：丢掉 id=102（低置信度），并按 x 重新排序。
      std::vector<auto_aim::roi::ImageDetection> kept;
      for (const auto & d : restored.detections->detections) {
        if (d.id != 102) kept.push_back(d);
      }
      std::sort(
        kept.begin(), kept.end(),
        [](const auto & a, const auto & b) { return a.geometry.center.x > b.geometry.center.x; });

      check(kept.size() == 2, "two detections remain after filtering");
      check(
        kept[0].id == 103 && kept[1].id == 101,
        "the reordered list must still carry the ORIGINAL ids (103, 101)");

      // 每个 ID 的几何必须与它自己的原始置信度一致。
      check(std::abs(kept[0].confidence - 0.85) < 1e-9, "id 103 must keep its own confidence");
      check(std::abs(kept[1].confidence - 0.95) < 1e-9, "id 101 must keep its own confidence");

      // 位置也不能串：103 的网络 x=250 比 101 的 x=50 大。
      check(
        kept[0].geometry.center.x > kept[1].geometry.center.x,
        "geometry must follow the id, not the list position");
    }
  }

  // -------------------------------------------------------------------
  // 3. 原始角点证据与最终框/中心/norm 三者一致
  // -------------------------------------------------------------------
  std::printf("3) raw corner evidence, box, center and norm agree\n");
  {
    FrameContext frame;
    frame.key = FrameKey{5, 9};
    frame.original_size = ImageSize{1600, 1200};

    DetectionPlan plan;
    plan.key = frame.key;
    plan.crop = CropRect{200, 100, 800, 600};
    plan.network_size = ImageSize{640, 640};

    const auto t = *auto_aim::roi::make_frame_transform(
                      frame, plan, ImageSize{640, 480}, std::array<int, 4>{0, 0, 0, 160})
                      .transform;

    NetworkDetections decoded;
    decoded.key = frame.key;
    decoded.detections.push_back(make_detection(7, 100, 100, 1, 0.9));

    const auto restored = auto_aim::roi::restore_to_original(decoded, t);
    check(restored.detections.has_value(), "restore succeeds");
    if (!restored.detections.has_value()) return 1;

    const auto & d = restored.detections->detections.at(0);

    // 原始角点证据必须存在且与几何角点一致。
    check(d.detector_corners_original.has_value(), "raw original corners must be kept");
    if (d.detector_corners_original.has_value()) {
      for (int i = 0; i < 4; ++i) {
        check(
          std::abs((*d.detector_corners_original)[i].x - d.geometry.corners[i].x) < 1e-12 &&
            std::abs((*d.detector_corners_original)[i].y - d.geometry.corners[i].y) < 1e-12,
          "raw corner evidence must equal the restored corners at this stage");
      }
    }

    // 中心与四角均值一致。
    const double cx = (d.geometry.corners[0].x + d.geometry.corners[1].x +
                       d.geometry.corners[2].x + d.geometry.corners[3].x) / 4.0;
    const double cy = (d.geometry.corners[0].y + d.geometry.corners[1].y +
                       d.geometry.corners[2].y + d.geometry.corners[3].y) / 4.0;
    check(std::abs(d.geometry.center.x - cx) < 1e-9, "center.x agrees with corners");
    check(std::abs(d.geometry.center.y - cy) < 1e-9, "center.y agrees with corners");

    // 框与角点包围盒一致（本用例角点是轴对齐的）。
    check(std::abs(d.geometry.box.x - d.geometry.corners[0].x) < 1e-9, "box.x = min corner x");
    check(
      std::abs(d.geometry.box.width - (d.geometry.corners[1].x - d.geometry.corners[0].x)) < 1e-9,
      "box.width spans the corners");

    // norm 按原图。
    check(
      std::abs(d.center_normalized.x - cx / 1600.0) < 1e-12, "norm uses original width");
    check(
      std::abs(d.center_normalized.y - cy / 1200.0) < 1e-12, "norm uses original height");
  }

  // -------------------------------------------------------------------
  // 4. 证据容器携带权重/点定义，不因裁剪而改变
  // -------------------------------------------------------------------
  std::printf("4) definition metadata propagates through the transform\n");
  {
    FrameContext frame;
    frame.key = FrameKey{8, 8};
    frame.original_size = ImageSize{800, 600};

    DetectionPlan plan;
    plan.key = frame.key;
    plan.crop = CropRect{0, 0, 400, 300};
    plan.network_size = ImageSize{640, 640};

    const auto t = *auto_aim::roi::make_frame_transform(
                      frame, plan, ImageSize{640, 480}, std::array<int, 4>{0, 0, 0, 160})
                      .transform;

    NetworkDetections decoded;
    decoded.key = frame.key;
    decoded.definition.weights_key = "assets/yolov5.xml";
    decoded.definition.keypoint_definition_key = "yolov5_four_keypoints_v1";
    decoded.detections.push_back(make_detection(1, 10, 10, 1, 0.9));

    const auto restored = auto_aim::roi::restore_to_original(decoded, t);
    check(restored.detections.has_value(), "restore succeeds");
    if (restored.detections.has_value()) {
      check(
        restored.detections->definition.weights_key == "assets/yolov5.xml",
        "weights key must propagate unchanged; cropping does not change the weights");
      check(
        restored.detections->definition.keypoint_definition_key ==
          "yolov5_four_keypoints_v1",
        "keypoint definition must propagate unchanged through the transform");
    }
  }

  // -------------------------------------------------------------------
  // 5. 伪检测被剔除后，其余 ID 不变
  // -------------------------------------------------------------------
  std::printf("5) removing a padding-region false positive does not disturb other ids\n");
  {
    FrameContext frame;
    frame.key = FrameKey{4, 4};
    frame.original_size = ImageSize{1000, 1000};

    DetectionPlan plan;
    plan.key = frame.key;
    plan.crop = CropRect{0, 0, 1000, 1000};

    // 内容区 500x500，右侧/下方补边。
    const auto t = *auto_aim::roi::make_frame_transform(
                      frame, plan, ImageSize{500, 500}, std::array<int, 4>{0, 0, 140, 140})
                      .transform;

    NetworkDetections decoded;
    decoded.key = frame.key;
    decoded.detections.push_back(make_detection(1, 10, 10, 1, 0.9));
    decoded.detections.push_back(make_detection(99, 560, 10, 1, 0.95));  // 补边伪检测
    decoded.detections.push_back(make_detection(2, 100, 10, 1, 0.8));

    const auto restored = auto_aim::roi::restore_to_original(decoded, t);
    check(restored.detections.has_value(), "restore succeeds");
    if (restored.detections.has_value()) {
      const auto & out = restored.detections->detections;
      check(out.size() == 2, "the padding false positive must be dropped");
      check(out[0].id == 1 && out[1].id == 2, "surviving ids keep their identity and order");
      check(out[0].confidence > out[1].confidence, "no evidence is swapped between survivors");
    }
  }

  std::printf("m03_evidence_identity: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
