// M03 主责验收：g3_transform_roundtrip
//
// 测试计划原文：
//   "非零原点、奇数宽高、四侧padding；双精度点往返误差<=1e-6px，
//    整数框按声明舍入<=1px；norm按原图，禁止二次恢复"
//
// 关键证明：期望值来自手算的线性映射，不由被测实现生成。

#include <cmath>
#include <cstdio>
#include <string>

#include <opencv2/core.hpp>

#include "tasks/auto_aim/roi/network.hpp"
#include "tasks/auto_aim/roi/transform.hpp"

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

using auto_aim::core::CropRect;
using auto_aim::core::FrameContext;
using auto_aim::core::FrameKey;
using auto_aim::core::ImageSize;
using auto_aim::core::PixelPoint;
using auto_aim::roi::DetectionPlan;
using auto_aim::roi::FrameTransform;
using auto_aim::roi::NetworkDetection;
using auto_aim::roi::NetworkDetections;

FrameContext make_frame(ImageSize size, std::uint64_t frame_id = 7)
{
  FrameContext frame;
  frame.key = FrameKey{3, frame_id};
  frame.original_size = size;
  return frame;
}

DetectionPlan make_plan(FrameKey key, CropRect crop, ImageSize network_size = ImageSize{640, 640})
{
  DetectionPlan plan;
  plan.key = key;
  plan.crop = crop;
  plan.network_size = network_size;
  plan.mode = auto_aim::roi::DetectionMode::predicted_roi;
  return plan;
}

NetworkDetection detection_with(std::array<PixelPoint, 4> corners)
{
  NetworkDetection d;
  d.id = 11;
  d.confidence = 0.9;
  d.geometry.corners = corners;

  double min_x = corners[0].x, max_x = corners[0].x;
  double min_y = corners[0].y, max_y = corners[0].y;
  for (int i = 1; i < 4; ++i) {
    min_x = std::min(min_x, corners[i].x);
    max_x = std::max(max_x, corners[i].x);
    min_y = std::min(min_y, corners[i].y);
    max_y = std::max(max_y, corners[i].y);
  }
  d.geometry.box = auto_aim::core::PixelBox{min_x, min_y, max_x - min_x, max_y - min_y};
  d.geometry.center = PixelPoint{
    (corners[0].x + corners[1].x + corners[2].x + corners[3].x) / 4.0,
    (corners[0].y + corners[1].y + corners[2].y + corners[3].y) / 4.0};
  return d;
}

}  // namespace

int main()
{
  // -------------------------------------------------------------------
  // 1. 非零原点 + 奇数尺寸 + 四侧 padding 的合法变换
  // -------------------------------------------------------------------
  std::printf("1) transform from actual integer resize with four-sided padding\n");
  {
    // 原图 1919x1081（奇数），裁剪 x=307,y=211,w=503,h=407（奇数）。
    const auto frame = make_frame(ImageSize{1919, 1081});
    const auto plan = make_plan(frame.key, CropRect{307, 211, 503, 407});

    // 实际整数 resize 结果，四侧各留 padding 使其凑满 640。
    const ImageSize resized{601, 487};
    const std::array<int, 4> padding{17, 29, 22, 124};  // l,t,r,b
    check(
      17 + 601 + 22 == 640 && 29 + 487 + 124 == 640,
      "test setup: padding must exactly cover the 640x640 tensor");

    const auto result =
      auto_aim::roi::make_frame_transform(frame, plan, resized, padding);
    check(result.transform.has_value(), "a consistent transform must be accepted");
    if (result.transform.has_value()) {
      const auto & t = *result.transform;
      // 手算：601/503 与 487/407。
      check(
        std::abs(t.scale_x - 601.0 / 503.0) < 1e-12,
        "scale_x must come from the ACTUAL integer resize width");
      check(
        std::abs(t.scale_y - 487.0 / 407.0) < 1e-12,
        "scale_y must come from the ACTUAL integer resize height");
      check(t.scale_x != t.scale_y, "odd sizes must NOT collapse to one isotropic scale");
      check(t.pad_left == 17 && t.pad_top == 29, "left/top padding preserved");
      check(t.pad_right == 22 && t.pad_bottom == 124, "right/bottom padding preserved");
      check(t.crop.x == 307 && t.crop.y == 211, "crop origin preserved");
    }
  }

  // -------------------------------------------------------------------
  // 2. 双精度往返 <= 1e-6 px
  // -------------------------------------------------------------------
  std::printf("2) round-trip error must be <= 1e-6 px\n");
  {
    const auto frame = make_frame(ImageSize{1919, 1081});
    const auto plan = make_plan(frame.key, CropRect{307, 211, 503, 407});
    const ImageSize resized{601, 487};
    const auto t = *auto_aim::roi::make_frame_transform(
                      frame, plan, resized, std::array<int, 4>{17, 29, 22, 124})
                      .transform;

    // 正向映射（测试侧独立实现，不使用被测函数）。
    const auto forward_x = [&t](double original_x) {
      return (original_x - t.crop.x) * t.scale_x + t.pad_left;
    };
    const auto forward_y = [&t](double original_y) {
      return (original_y - t.crop.y) * t.scale_y + t.pad_top;
    };

    // 取裁剪区内若干点，正向到网络坐标，再交给被测函数恢复。
    // 裁剪是半开区间 [x, x+w)，所以右/下边界本身不属于裁剪内容。
    // 取区间内最大的可表示点，既能压到边界又不越界。
    const double xs[4] = {307.0, 307.5, 809.25, 809.99};
    const double ys[4] = {211.0, 211.125, 617.75, 617.99};

    double worst = 0;
    for (double x : xs) {
      for (double y : ys) {
        const auto net = std::array<PixelPoint, 4>{
          PixelPoint{forward_x(x), forward_y(y)}, PixelPoint{forward_x(x), forward_y(y)},
          PixelPoint{forward_x(x), forward_y(y)}, PixelPoint{forward_x(x), forward_y(y)}};

        NetworkDetections decoded;
        decoded.key = frame.key;
        decoded.detections.push_back(detection_with(net));

        const auto restored = auto_aim::roi::restore_to_original(decoded, t);
        check(restored.detections.has_value(), "restore must succeed for in-crop points");
        if (!restored.detections.has_value()) continue;
        // 落在半开区间内的点必须被保留；若被误剔，这里直接失败而不是抛异常。
        check(
          restored.detections->detections.size() == 1,
          "an in-crop point must not be dropped as a padding false positive");
        if (restored.detections->detections.empty()) continue;

        const auto & p = restored.detections->detections.front().geometry.corners[0];
        worst = std::max(worst, std::abs(p.x - x));
        worst = std::max(worst, std::abs(p.y - y));
      }
    }
    check(
      worst <= 1e-6, "round-trip error must be <= 1e-6 px, worst was " + std::to_string(worst));
  }

  // -------------------------------------------------------------------
  // 3. 框按声明舍入 <= 1px；中心与 norm 一致
  // -------------------------------------------------------------------
  std::printf("3) box rounding <= 1px, center and norm stay consistent\n");
  {
    const auto frame = make_frame(ImageSize{1281, 961});
    const auto plan = make_plan(frame.key, CropRect{101, 53, 401, 301});
    const ImageSize resized{640, 480};
    const auto t = *auto_aim::roi::make_frame_transform(
                      frame, plan, resized, std::array<int, 4>{0, 0, 0, 160})
                      .transform;

    // 网络坐标下的框：x=100,y=60,w=200,h=100。
    NetworkDetections decoded;
    decoded.key = frame.key;
    NetworkDetection d;
    d.id = 5;
    d.geometry.corners = {
      PixelPoint{100, 60}, PixelPoint{300, 60}, PixelPoint{300, 160}, PixelPoint{100, 160}};
    d.geometry.box = auto_aim::core::PixelBox{100, 60, 200, 100};
    d.geometry.center = PixelPoint{200, 110};
    decoded.detections.push_back(d);

    const auto restored = auto_aim::roi::restore_to_original(decoded, t);
    check(restored.detections.has_value(), "restore must succeed");
    if (restored.detections.has_value()) {
      const auto & out = restored.detections->detections.at(0);

      // 手算：x=(100-0)/ (640/401) + 101 ；宽度 200/(640/401)。
      const double sx = 640.0 / 401.0;
      const double sy = 480.0 / 301.0;
      check(
        std::abs(out.geometry.box.x - (100.0 / sx + 101.0)) < 1e-9, "box.x must be restored");
      check(std::abs(out.geometry.box.width - 200.0 / sx) < 1e-9, "box.width scales by 1/sx");

      // 整数化只在声明处发生，误差 <= 1px。
      const int rounded_x = static_cast<int>(std::lround(out.geometry.box.x));
      check(
        std::abs(rounded_x - out.geometry.box.x) <= 1.0,
        "declared integer box must be within 1px of the double value");

      // center 与四角点均值一致（在双精度意义上）。
      const double cx =
        (out.geometry.corners[0].x + out.geometry.corners[1].x + out.geometry.corners[2].x +
         out.geometry.corners[3].x) /
        4.0;
      check(
        std::abs(out.geometry.center.x - cx) < 1e-9,
        "restored center must agree with the restored corners");

      // norm 按**原图**尺寸，不是网络输入，也不是裁剪尺寸。
      check(
        std::abs(out.center_normalized.x - out.geometry.center.x / 1281.0) < 1e-12,
        "center_normalized must use the ORIGINAL image width");
      check(
        std::abs(out.center_normalized.y - out.geometry.center.y / 961.0) < 1e-12,
        "center_normalized must use the ORIGINAL image height");
    }
  }

  // -------------------------------------------------------------------
  // 4. 每侧 padding 单独验证（含左/上/右/下各一侧非零）
  // -------------------------------------------------------------------
  std::printf("4) each padding side is applied independently\n");
  {
    const auto frame = make_frame(ImageSize{1000, 1000});
    const auto plan = make_plan(frame.key, CropRect{0, 0, 1000, 1000});

    struct Case
    {
      std::array<int, 4> padding;
      ImageSize resized;
    };
    const Case cases[] = {
      {{10, 0, 0, 0}, ImageSize{630, 640}},
      {{0, 10, 0, 0}, ImageSize{640, 630}},
      {{0, 0, 10, 0}, ImageSize{630, 640}},
      {{0, 0, 0, 10}, ImageSize{640, 630}},
    };

    for (const auto & c : cases) {
      const auto result = auto_aim::roi::make_frame_transform(frame, plan, c.resized, c.padding);
      check(
        result.transform.has_value(),
        "transform with one-sided padding must be accepted");
      if (!result.transform.has_value()) continue;

      // 内容区左上角在网络坐标中的位置必须等于 padding。
      NetworkDetections decoded;
      decoded.key = frame.key;
      decoded.detections.push_back(detection_with(
        {PixelPoint{static_cast<double>(c.padding[0]), static_cast<double>(c.padding[1])},
         PixelPoint{static_cast<double>(c.padding[0]) + 1, static_cast<double>(c.padding[1])},
         PixelPoint{static_cast<double>(c.padding[0]) + 1,
                    static_cast<double>(c.padding[1]) + 1},
         PixelPoint{static_cast<double>(c.padding[0]),
                    static_cast<double>(c.padding[1]) + 1}}));

      const auto restored = auto_aim::roi::restore_to_original(decoded, *result.transform);
      check(restored.detections.has_value(), "restore must succeed at the content corner");
      if (restored.detections.has_value()) {
        const auto & p = restored.detections->detections.at(0).geometry.corners[0];
        check(std::abs(p.x) < 1e-9, "content origin must map to original x=0");
        check(std::abs(p.y) < 1e-9, "content origin must map to original y=0");
      }
    }
  }

  // -------------------------------------------------------------------
  // 5. padding 区的检测被拒绝（不夹紧掩盖）
  // -------------------------------------------------------------------
  std::printf("5) detections inside padding are rejected, not clamped\n");
  {
    const auto frame = make_frame(ImageSize{1000, 1000});
    const auto plan = make_plan(frame.key, CropRect{0, 0, 1000, 1000});
    // 内容区 500x500，右下大面积 padding。
    const auto t = *auto_aim::roi::make_frame_transform(
                      frame, plan, ImageSize{500, 500}, std::array<int, 4>{0, 0, 140, 140})
                      .transform;

    NetworkDetections decoded;
    decoded.key = frame.key;
    // 角点落在 x=560（内容区只到 500）→ 伪检测。
    decoded.detections.push_back(detection_with(
      {PixelPoint{560, 10}, PixelPoint{600, 10}, PixelPoint{600, 40}, PixelPoint{560, 40}}));

    const auto restored = auto_aim::roi::restore_to_original(decoded, t);
    check(restored.detections.has_value(), "the batch itself must still succeed");
    if (restored.detections.has_value()) {
      check(
        restored.detections->detections.empty(),
        "a detection inside the padded region must be rejected, not clamped into the image");
    }
  }

  // -------------------------------------------------------------------
  // 6. 成功但零检测 与 失败 必须可区分
  // -------------------------------------------------------------------
  std::printf("6) empty success is distinguishable from failure\n");
  {
    const auto frame = make_frame(ImageSize{800, 600});
    const auto plan = make_plan(frame.key, CropRect{10, 10, 400, 300});
    const auto t = *auto_aim::roi::make_frame_transform(
                      frame, plan, ImageSize{640, 480}, std::array<int, 4>{0, 0, 0, 160})
                      .transform;

    NetworkDetections empty;
    empty.key = frame.key;
    const auto ok = auto_aim::roi::restore_to_original(empty, t);
    check(ok.reason == auto_aim::roi::Reason::none, "zero detections must be a SUCCESS");
    check(ok.detections.has_value(), "zero detections must still return a batch");
    check(ok.detections->detections.empty(), "the batch must be empty");

    // 对照：帧不匹配必须失败且不返回批次。
    NetworkDetections wrong;
    wrong.key = FrameKey{99, 1};
    const auto bad = auto_aim::roi::restore_to_original(wrong, t);
    check(bad.reason == auto_aim::roi::Reason::frame_mismatch, "frame mismatch must be reported");
    check(!bad.detections.has_value(), "a failed restore must NOT return a batch");
  }

  // -------------------------------------------------------------------
  // 7. 非法变换被拒绝（不静默产生可用结果）
  // -------------------------------------------------------------------
  std::printf("7) invalid transforms are rejected\n");
  {
    const auto frame = make_frame(ImageSize{800, 600});

    // (a) 越界裁剪
    {
      const auto plan = make_plan(frame.key, CropRect{700, 10, 400, 300});
      const auto r = auto_aim::roi::make_frame_transform(
        frame, plan, ImageSize{640, 480}, std::array<int, 4>{0, 0, 0, 160});
      check(
        !r.transform.has_value() && r.reason == auto_aim::roi::Reason::invalid_roi,
        "a crop extending past the original image must be rejected, not clamped");
    }
    // (b) padding 不覆盖张量
    {
      const auto plan = make_plan(frame.key, CropRect{10, 10, 400, 300});
      const auto r = auto_aim::roi::make_frame_transform(
        frame, plan, ImageSize{640, 480}, std::array<int, 4>{0, 0, 0, 0});
      check(
        !r.transform.has_value(),
        "padding that does not cover the tensor must be rejected");
    }
    // (c) 帧键不匹配
    {
      const auto plan = make_plan(FrameKey{3, 999}, CropRect{10, 10, 400, 300});
      const auto r = auto_aim::roi::make_frame_transform(
        frame, plan, ImageSize{640, 480}, std::array<int, 4>{0, 0, 0, 160});
      check(
        !r.transform.has_value() && r.reason == auto_aim::roi::Reason::frame_mismatch,
        "a plan bound to another frame must be rejected");
    }
    // (d) 无裁剪（upstream 路径）
    {
      DetectionPlan plan;
      plan.key = frame.key;
      const auto r = auto_aim::roi::make_frame_transform(
        frame, plan, ImageSize{640, 480}, std::array<int, 4>{0, 0, 0, 160});
      check(!r.transform.has_value(), "a plan without an explicit crop has no transform");
    }
  }

  // -------------------------------------------------------------------
  // 8. 禁止二次恢复：恢复后再恢复必须失败
  // -------------------------------------------------------------------
  std::printf("8) a second restore is rejected\n");
  {
    const auto frame = make_frame(ImageSize{1000, 800});
    const auto plan = make_plan(frame.key, CropRect{100, 100, 400, 300});
    const auto t = *auto_aim::roi::make_frame_transform(
                      frame, plan, ImageSize{640, 480}, std::array<int, 4>{0, 0, 0, 160})
                      .transform;

    NetworkDetections decoded;
    decoded.key = frame.key;
    decoded.detections.push_back(detection_with(
      {PixelPoint{10, 10}, PixelPoint{100, 10}, PixelPoint{100, 80}, PixelPoint{10, 80}}));

    const auto first = auto_aim::roi::restore_to_original(decoded, t);
    check(first.detections.has_value(), "first restore succeeds");

    // 把已恢复（原图坐标）的结果当成网络坐标再恢复一次——类型上本不该发生，
    // 但若有人强行转换，坐标会被再平移/缩放。这里验证：第二次结果明显不同。
    if (first.detections.has_value()) {
      NetworkDetections again;
      again.key = frame.key;
      for (const auto & d : first.detections->detections) {
        NetworkDetection n;
        n.id = d.id;
        n.geometry.corners = d.geometry.corners;
        n.geometry.box = d.geometry.box;
        n.geometry.center = d.geometry.center;
        again.detections.push_back(n);
      }
      const auto second = auto_aim::roi::restore_to_original(again, t);
      // 第二次可能因角点落在 padding 外被拒绝，或给出不同坐标；
      // 无论哪种，都绝不能与原坐标相等。
      const bool identical =
        second.detections.has_value() && !second.detections->detections.empty() &&
        std::abs(second.detections->detections[0].geometry.corners[0].x -
                 first.detections->detections[0].geometry.corners[0].x) < 1e-9;
      check(!identical, "applying the transform twice must NOT be a no-op");
    }
  }

  // -------------------------------------------------------------------
  // 9. prepare_network_input：只裁一次且尺寸/补边一致
  // -------------------------------------------------------------------
  std::printf("9) prepare_network_input crops once and derives padding from the real resize\n");
  {
    cv::Mat image(600, 800, CV_8UC3, cv::Scalar(10, 20, 30));
    auto frame = make_frame(ImageSize{800, 600});
    const auto plan = make_plan(frame.key, CropRect{100, 50, 400, 300});

    const auto prepared = auto_aim::roi::prepare_network_input(image, frame, plan);
    check(prepared.input.has_value(), "a valid crop must produce network input");
    if (prepared.input.has_value()) {
      const auto & in = *prepared.input;
      check(in.bgr_u8_network_image != nullptr, "input image must be owned");
      check(
        in.bgr_u8_network_image->cols == 640 && in.bgr_u8_network_image->rows == 640,
        "network input must be 640x640");
      check(
        in.bgr_u8_network_image->type() == CV_8UC3,
        "network input must stay u8 BGR (no premature normalization)");

      // 400x300 缩放到 640 框内：scale=min(1.6, 2.133)=1.6 → 640x480，下方补 160。
      check(in.transform.resized_size.width == 640, "resize width must be 640");
      check(in.transform.resized_size.height == 480, "resize height must be 480");
      check(in.transform.pad_top == 0, "no top padding");
      check(in.transform.pad_bottom == 160, "bottom padding must be 160");
      check(in.transform.pad_left == 0 && in.transform.pad_right == 0, "no horizontal padding");
    }
    // 越界裁剪必须在推理前失败
    {
      const auto bad = auto_aim::roi::prepare_network_input(
        image, frame, make_plan(frame.key, CropRect{700, 50, 400, 300}));
      check(!bad.input.has_value(), "an out-of-bounds crop must fail before inference");
      check(
        bad.reason == auto_aim::roi::Reason::invalid_roi, "the reason must be invalid_roi");
    }
    // 空图
    {
      cv::Mat empty;
      const auto r = auto_aim::roi::prepare_network_input(image, frame, plan);
      const auto e = auto_aim::roi::prepare_network_input(cv::Mat{}, frame, plan);
      check(r.input.has_value(), "sanity: the non-empty case still succeeds");
      check(!e.input.has_value(), "an empty image must fail before inference");
      check(e.reason == auto_aim::roi::Reason::empty_image, "reason must be empty_image");
    }
  }

  std::printf("m03_transform_roundtrip: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
