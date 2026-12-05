// 解码布局验收：两个分支各自的真实输出定义。
//
// 关键：v5 的关键点列不是自然顺序（{0,1},{6,7},{4,5},{2,3}），
// v11 需要转置且关键点需按自身点序重排。用可控张量逐列验证，
// 不用被测实现生成期望值。

#include <cmath>
#include <cstdio>
#include <string>

#include <opencv2/core.hpp>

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

using auto_aim::core::FrameKey;

double sigmoid_ref(double x) { return 1.0 / (1.0 + std::exp(-x)); }

}  // namespace

int main()
{
  const FrameKey key{1, 42};

  // -------------------------------------------------------------------
  // 1. v5：关键点列映射 {0,1},{6,7},{4,5},{2,3}
  // -------------------------------------------------------------------
  std::printf("1) v5 keypoint columns follow the branch's real layout\n");
  {
    // 22 列：4 组关键点(8) + objectness(1) + 颜色(4) + 号码(9)
    cv::Mat output(1, 22, CV_32F, cv::Scalar(0));
    float * row = output.ptr<float>(0);

    // 给每一列一个可区分的值。
    // 期望角点0 = 列(0,1)，角点1 = 列(6,7)，角点2 = 列(4,5)，角点3 = 列(2,3)
    row[0] = 10;  row[1] = 11;   // corner0
    row[2] = 20;  row[3] = 21;   // 该列对应角点 3
    row[4] = 30;  row[5] = 31;   // 该列对应角点 2
    row[6] = 40;  row[7] = 41;   // 该列对应角点 1
    row[8] = 0.0f;               // objectness = 0 → sigmoid(0) = 0.5

    row[9] = 0.1f; row[10] = 0.9f; row[11] = 0.2f; row[12] = 0.05f;  // 颜色：最大 index 1
    // 号码 9 类，最大在 index 3
    for (int i = 0; i < 9; ++i) row[13 + i] = 0.1f;
    row[13 + 3] = 0.8f;

    const auto decoded = auto_aim::roi::decode_yolov5_output(output, key);
    check(decoded.detections.size() == 1, "one anchor row must produce one detection");
    if (decoded.detections.size() == 1) {
      const auto & d = decoded.detections[0];
      check(d.geometry.corners[0].x == 10 && d.geometry.corners[0].y == 11, "corner0 = columns(0,1)");
      check(d.geometry.corners[1].x == 40 && d.geometry.corners[1].y == 41, "corner1 = columns(6,7)");
      check(d.geometry.corners[2].x == 30 && d.geometry.corners[2].y == 31, "corner2 = columns(4,5)");
      check(d.geometry.corners[3].x == 20 && d.geometry.corners[3].y == 21, "corner3 = columns(2,3)");

      check(
        std::abs(d.confidence - 0.5) < 1e-6,
        "v5 confidence is sigmoid(objectness), got " + std::to_string(d.confidence));
      check(d.classes.color_id == 1, "v5 color argmax must be 1");
      check(d.classes.number_id == 3, "v5 number argmax must be 3");
      check(
        d.classes.encoding == auto_aim::observation::ScoreEncoding::logits,
        "v5 class evidence stays logits; must not be silently converted to probabilities");
    }
  }

  // -------------------------------------------------------------------
  // 2. v5：objectness 经 sigmoid，非单调映射不得被当成概率直接使用
  // -------------------------------------------------------------------
  std::printf("2) v5 objectness is squashed through sigmoid\n");
  {
    cv::Mat output(1, 22, CV_32F, cv::Scalar(0));
    output.ptr<float>(0)[8] = 2.0f;  // sigmoid(2) ≈ 0.8808

    const auto decoded = auto_aim::roi::decode_yolov5_output(output, key);
    check(decoded.detections.size() == 1, "one row");
    if (decoded.detections.size() == 1) {
      check(
        std::abs(decoded.detections[0].confidence - sigmoid_ref(2.0)) < 1e-6,
        "confidence must be sigmoid(objectness), not the raw logit");
    }

    // 列数不足 22：应返回空而不是越界读。
    cv::Mat narrow(1, 15, CV_32F, cv::Scalar(0));
    const auto bad = auto_aim::roi::decode_yolov5_output(narrow, key);
    check(bad.detections.empty(), "a tensor with too few columns must decode to nothing");
  }

  // -------------------------------------------------------------------
  // 3. v11：转置 + 类别 argmax + 关键点重排
  // -------------------------------------------------------------------
  std::printf("3) v11 transposes and reorders keypoints per its own convention\n");
  {
    // 真实形状 [1, 50, 8400]；这里用 2 个 anchor、4 类 + 8 关键点 = 16 行。
    const int class_count = 4;
    const int rows = 4 + class_count + 8;
    cv::Mat output(rows, 2, CV_32F, cv::Scalar(0));

    // anchor 0：故意把四个关键点乱序给出，验证重排到 上左/上右/下右/下左。
    output.at<float>(0, 0) = 320;  // cx
    output.at<float>(1, 0) = 240;  // cy
    output.at<float>(2, 0) = 100;  // w
    output.at<float>(3, 0) = 60;   // h
    // 类别：index 2 最大
    output.at<float>(4 + 0, 0) = 0.1f;
    output.at<float>(4 + 1, 0) = 0.2f;
    output.at<float>(4 + 2, 0) = 0.7f;
    output.at<float>(4 + 3, 0) = 0.05f;

    const int kp = 4 + class_count;
    // 乱序输入：bottom-right, top-left, top-right, bottom-left
    output.at<float>(kp + 0, 0) = 400; output.at<float>(kp + 1, 0) = 300;  // BR
    output.at<float>(kp + 2, 0) = 100; output.at<float>(kp + 3, 0) = 100;  // TL
    output.at<float>(kp + 4, 0) = 380; output.at<float>(kp + 5, 0) = 90;   // TR
    output.at<float>(kp + 6, 0) = 110; output.at<float>(kp + 7, 0) = 310;  // BL

    // anchor 1：全低分，验证各自独立解释。
    output.at<float>(4 + 3, 1) = 0.4f;

    const auto decoded = auto_aim::roi::decode_yolo11_output(output, key);
    check(decoded.detections.size() == 2, "two anchors must produce two detections");
    if (decoded.detections.size() == 2) {
      const auto & d = decoded.detections[0];
      check(d.classes.class_id == 2, "v11 class argmax must be 2");
      check(
        std::abs(d.confidence - 0.7) < 1e-6,
        "v11 uses the raw class score as confidence (already a probability)");
      check(
        d.classes.encoding == auto_aim::observation::ScoreEncoding::probabilities,
        "v11 class evidence is probabilities");

      // 重排后：0=TL(100,100) 1=TR(380,90) 2=BR(400,300) 3=BL(110,310)
      check(d.geometry.corners[0].x == 100 && d.geometry.corners[0].y == 100, "corner0 = top-left");
      check(d.geometry.corners[1].x == 380 && d.geometry.corners[1].y == 90, "corner1 = top-right");
      check(d.geometry.corners[2].x == 400 && d.geometry.corners[2].y == 300, "corner2 = bottom-right");
      check(d.geometry.corners[3].x == 110 && d.geometry.corners[3].y == 310, "corner3 = bottom-left");

      // 框来自 xywh（中心式），不是四角包围框。
      check(
        std::abs(d.geometry.box.x - (320 - 50)) < 1e-6, "v11 box.x = cx - w/2");
      check(
        std::abs(d.geometry.box.y - (240 - 30)) < 1e-6, "v11 box.y = cy - h/2");
      check(std::abs(d.geometry.box.width - 100) < 1e-6, "v11 box.width = w");

      check(decoded.detections[1].classes.class_id == 3, "second anchor resolves independently");
    }
  }

  // -------------------------------------------------------------------
  // 4. 分支差异：同一数值在 v5 与 v11 下置信度解释不同
  // -------------------------------------------------------------------
  std::printf("4) the two branches interpret scores differently\n");
  {
    // v5 的 0.5 是 logit → sigmoid 后 0.62；v11 的 0.5 直接用。
    // 这正是"不能套标准通用 YOLO 输出假设"的具体体现。
    cv::Mat v5(1, 22, CV_32F, cv::Scalar(0));
    v5.ptr<float>(0)[8] = 0.5f;
    const auto d5 = auto_aim::roi::decode_yolov5_output(v5, key);

    const int class_count = 3;
    const int rows = 4 + class_count + 8;
    cv::Mat v11(rows, 1, CV_32F, cv::Scalar(0));
    v11.at<float>(4, 0) = 0.5f;
    const auto d11 = auto_aim::roi::decode_yolo11_output(v11, key);

    check(d5.detections.size() == 1 && d11.detections.size() == 1, "both decode one detection");
    if (d5.detections.size() == 1 && d11.detections.size() == 1) {
      check(
        std::abs(d5.detections[0].confidence - sigmoid_ref(0.5)) < 1e-6,
        "v5 applies sigmoid to the same numeric value");
      check(
        std::abs(d11.detections[0].confidence - 0.5) < 1e-6,
        "v11 uses it directly; the two branches must NOT share one interpretation");
    }
  }

  // -------------------------------------------------------------------
  // 5. 空/畸形输入不产生伪检测
  // -------------------------------------------------------------------
  std::printf("5) empty or malformed tensors produce no fabricated detections\n");
  {
    check(
      auto_aim::roi::decode_yolov5_output(cv::Mat(), key).detections.empty(),
      "empty v5 tensor decodes to nothing");
    check(
      auto_aim::roi::decode_yolo11_output(cv::Mat(), key).detections.empty(),
      "empty v11 tensor decodes to nothing");

    // 错误元素类型
    cv::Mat u8(1, 22, CV_8U, cv::Scalar(0));
    check(
      auto_aim::roi::decode_yolov5_output(u8, key).detections.empty(),
      "a non-f32 tensor must not be reinterpreted as float");

    // 帧键必须原样传播，不被解码篡改。
    cv::Mat v5(1, 22, CV_32F, cv::Scalar(0));
    const auto decoded = auto_aim::roi::decode_yolov5_output(v5, FrameKey{9, 123});
    check(
      decoded.key.stream_epoch == 9 && decoded.key.frame_id == 123,
      "decoded detections must carry the requested frame key");
  }

  std::printf("m03_decode_layout: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
