#include "transform.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/opencv.hpp>

namespace auto_aim::roi
{
namespace
{
// 网络坐标是否落在真实图像内容区（而非补边区）。
// 补边区里的"检测"是伪检测：模型在填充像素上响应，不对应原图任何内容。
bool inside_content(int v, int pad, int resized, int network)
{
  if (v < 0 || v >= network) return false;
  return v >= pad && v < pad + resized;
}

bool finite(double v) { return std::isfinite(v); }
bool finite_point(const core::PixelPoint & p) { return finite(p.x) && finite(p.y); }

// v5：输出列布局为 4 组关键点 + objectness + 颜色独热 + 号码独热。
// 关键点列不是自然顺序，必须按分支真实定义还原。
constexpr int kV5KeypointColumns[4][2] = {{0, 1}, {6, 7}, {4, 5}, {2, 3}};
constexpr int kV5ObjectnessColumn = 8;
constexpr int kV5ColorBegin = 9, kV5ColorCount = 4;
constexpr int kV5NumberBegin = 13, kV5NumberCount = 9;
constexpr int kV5MinColumns = kV5NumberBegin + kV5NumberCount;

// v11：每行 xywh + 类别概率 + 4 组关键点，无 objectness，分数已是概率。
constexpr int kV11KeypointCount = 4;
constexpr int kV11KeypointValues = kV11KeypointCount * 2;

double sigmoid(double x)
{
  if (x > 0) return 1.0 / (1.0 + std::exp(-x));
  return std::exp(x) / (1.0 + std::exp(x));
}

// 11 分支的真实点序：上左、上右、下右、下左。
void sort_keypoints_like_yolo11(std::array<core::PixelPoint, 4> & kp)
{
  std::array<core::PixelPoint, 4> sorted = kp;
  std::sort(
    sorted.begin(), sorted.end(),
    [](const core::PixelPoint & a, const core::PixelPoint & b) { return a.y < b.y; });

  std::array<core::PixelPoint, 2> top = {sorted[0], sorted[1]};
  std::array<core::PixelPoint, 2> bottom = {sorted[2], sorted[3]};
  std::sort(
    top.begin(), top.end(),
    [](const core::PixelPoint & a, const core::PixelPoint & b) { return a.x < b.x; });
  std::sort(
    bottom.begin(), bottom.end(),
    [](const core::PixelPoint & a, const core::PixelPoint & b) { return a.x < b.x; });

  kp[0] = top[0];
  kp[1] = top[1];
  kp[2] = bottom[1];
  kp[3] = bottom[0];
}

// 由四角点求轴对齐包围框；保持网络坐标，恢复时再统一变换。
core::PixelBox box_of(const std::array<core::PixelPoint, 4> & corners)
{
  double min_x = corners[0].x, max_x = corners[0].x;
  double min_y = corners[0].y, max_y = corners[0].y;
  for (int i = 1; i < 4; ++i) {
    min_x = std::min(min_x, corners[i].x);
    max_x = std::max(max_x, corners[i].x);
    min_y = std::min(min_y, corners[i].y);
    max_y = std::max(max_y, corners[i].y);
  }
  return core::PixelBox{min_x, min_y, max_x - min_x, max_y - min_y};
}

core::PixelPoint mean_of(const std::array<core::PixelPoint, 4> & c)
{
  return core::PixelPoint{
    (c[0].x + c[1].x + c[2].x + c[3].x) / 4.0, (c[0].y + c[1].y + c[2].y + c[3].y) / 4.0};
}

template <typename T>
int argmax(const T * values, int count, double * best)
{
  int index = 0;
  double top = static_cast<double>(values[0]);
  for (int i = 1; i < count; ++i) {
    const double v = static_cast<double>(values[i]);
    if (v > top) {
      top = v;
      index = i;
    }
  }
  if (best) *best = top;
  return index;
}

}  // namespace

TransformResult make_frame_transform(
  const core::FrameContext & frame, const DetectionPlan & plan, ImageSize actual_resized_size,
  std::array<int, 4> padding_left_top_right_bottom)
{
  TransformResult result;

  // upstream 参考路径由原 use_roi_ 管理，没有本帧显式裁剪，也就没有可恢复的变换。
  if (!plan.crop.has_value()) {
    result.reason = Reason::invalid_transform;
    return result;
  }
  if (plan.key.stream_epoch != frame.key.stream_epoch || plan.key.frame_id != frame.key.frame_id) {
    result.reason = Reason::frame_mismatch;
    return result;
  }

  const auto & crop = *plan.crop;
  const auto & original = frame.original_size;
  if (crop.width <= 0 || crop.height <= 0) {
    result.reason = Reason::invalid_roi;
    return result;
  }
  // 半开区间必须在原图内；不夹紧越界裁剪来掩盖调用方的错误。
  if (
    crop.x < 0 || crop.y < 0 || crop.x + crop.width > original.width ||
    crop.y + crop.height > original.height) {
    result.reason = Reason::invalid_roi;
    return result;
  }
  if (actual_resized_size.width <= 0 || actual_resized_size.height <= 0) {
    result.reason = Reason::invalid_transform;
    return result;
  }
  if (
    actual_resized_size.width > plan.network_size.width ||
    actual_resized_size.height > plan.network_size.height) {
    result.reason = Reason::invalid_transform;
    return result;
  }

  const int pad_left = padding_left_top_right_bottom[0];
  const int pad_top = padding_left_top_right_bottom[1];
  const int pad_right = padding_left_top_right_bottom[2];
  const int pad_bottom = padding_left_top_right_bottom[3];
  if (pad_left < 0 || pad_top < 0 || pad_right < 0 || pad_bottom < 0) {
    result.reason = Reason::invalid_transform;
    return result;
  }
  // 声明的 padding 必须恰好覆盖实际张量，否则恢复会用错的 offset。
  if (
    pad_left + actual_resized_size.width + pad_right != plan.network_size.width ||
    pad_top + actual_resized_size.height + pad_bottom != plan.network_size.height) {
    result.reason = Reason::invalid_transform;
    return result;
  }

  // 缩放因子来自实际整数 resize 结果，不复用理想 scale：横向与纵向的取整差异真实存在。
  const double scale_x = static_cast<double>(actual_resized_size.width) / crop.width;
  const double scale_y = static_cast<double>(actual_resized_size.height) / crop.height;
  if (!finite(scale_x) || !finite(scale_y) || scale_x <= 0 || scale_y <= 0) {
    result.reason = Reason::invalid_transform;
    return result;
  }

  FrameTransform transform;
  transform.key = frame.key;
  transform.original_size = original;
  transform.crop = crop;
  transform.network_size = plan.network_size;
  transform.resized_size = actual_resized_size;
  transform.scale_x = scale_x;
  transform.scale_y = scale_y;
  transform.pad_left = pad_left;
  transform.pad_top = pad_top;
  transform.pad_right = pad_right;
  transform.pad_bottom = pad_bottom;

  result.transform = transform;
  result.reason = Reason::none;
  return result;
}

RestoreResult restore_to_original(
  const NetworkDetections & network_detections, const FrameTransform & transform)
{
  RestoreResult result;

  if (
    network_detections.key.stream_epoch != transform.key.stream_epoch ||
    network_detections.key.frame_id != transform.key.frame_id) {
    result.reason = Reason::frame_mismatch;
    return result;
  }
  if (
    transform.crop.width <= 0 || transform.crop.height <= 0 || transform.scale_x <= 0 ||
    transform.scale_y <= 0 || !finite(transform.scale_x) || !finite(transform.scale_y)) {
    result.reason = Reason::invalid_transform;
    return result;
  }
  if (transform.original_size.width <= 0 || transform.original_size.height <= 0) {
    result.reason = Reason::invalid_transform;
    return result;
  }

  const auto restore_x = [&transform](double v) {
    return (v - transform.pad_left) / transform.scale_x + transform.crop.x;
  };
  const auto restore_y = [&transform](double v) {
    return (v - transform.pad_top) / transform.scale_y + transform.crop.y;
  };

  ImageDetections output;
  output.key = network_detections.key;
  output.definition = network_detections.definition;
  output.detections.reserve(network_detections.detections.size());

  for (const auto & source : network_detections.detections) {
    // 任何非有限值都让整条检测失效：不能靠夹紧掩盖坏数据。
    bool valid = true;
    std::array<core::PixelPoint, 4> restored{};
    for (int i = 0; i < 4; ++i) {
      const auto & corner = source.geometry.corners[i];
      if (!finite_point(corner)) {
        valid = false;
        break;
      }
      // 角点落在补边区说明它不是原图内容的响应。
      if (
        !inside_content(
          static_cast<int>(std::floor(corner.x)), transform.pad_left, transform.resized_size.width,
          transform.network_size.width) ||
        !inside_content(
          static_cast<int>(std::floor(corner.y)), transform.pad_top, transform.resized_size.height,
          transform.network_size.height)) {
        valid = false;
        break;
      }
      restored[i] = core::PixelPoint{restore_x(corner.x), restore_y(corner.y)};
    }
    if (!valid) continue;

    const auto box_net = source.geometry.box;
    if (!finite(box_net.x) || !finite(box_net.y) || !finite(box_net.width) ||
        !finite(box_net.height) || box_net.width < 0 || box_net.height < 0) {
      continue;
    }
    const auto center_net = source.geometry.center;
    if (!finite_point(center_net)) continue;

    ImageDetection detection;
    // 稳定观测 ID 原样传播：过滤/重排后仍按 ID 连接，不依赖列表位置。
    detection.id = source.id;
    detection.confidence = source.confidence;
    detection.classes = source.classes;
    detection.geometry.corners = restored;
    detection.geometry.box = core::PixelBox{
      restore_x(box_net.x), restore_y(box_net.y), box_net.width / transform.scale_x,
      box_net.height / transform.scale_y};
    detection.geometry.center = core::PixelPoint{restore_x(center_net.x), restore_y(center_net.y)};

    // 归一化坐标一律按**原图**尺寸，不按网络输入或裁剪尺寸。
    detection.center_normalized = core::PixelPoint{
      detection.geometry.center.x / transform.original_size.width,
      detection.geometry.center.y / transform.original_size.height};

    // 保留修正前的原图角点，便于比较修正是否引入偏差。
    detection.detector_corners_original = restored;

    output.detections.push_back(std::move(detection));
  }

  result.detections = std::move(output);
  result.reason = Reason::none;
  return result;
}

NetworkDetections decode_yolov5_output(const cv::Mat & output, FrameKey key)
{
  NetworkDetections result;
  result.key = key;

  if (output.empty() || output.type() != CV_32F) return result;
  if (output.cols < kV5MinColumns) return result;

  const int rows = output.rows;
  result.detections.reserve(static_cast<std::size_t>(rows));

  for (int r = 0; r < rows; ++r) {
    const float * row = output.ptr<float>(r);

    // 该分支对 objectness 取 sigmoid；类别独热保持 logits，不在此伪造概率。
    const double score = sigmoid(row[kV5ObjectnessColumn]);

    NetworkDetection detection;
    detection.classes.mapping_key = "armor_properties_v1";
    detection.id = static_cast<observation::ObservationId>(r) + 1;
    detection.confidence = score;

    std::array<core::PixelPoint, 4> corners{};
    for (int i = 0; i < 4; ++i) {
      corners[i] =
        core::PixelPoint{row[kV5KeypointColumns[i][0]], row[kV5KeypointColumns[i][1]]};
    }
    detection.geometry.corners = corners;
    detection.geometry.box = box_of(corners);
    detection.geometry.center = mean_of(corners);

    detection.classes.encoding = observation::ScoreEncoding::logits;
    detection.classes.color_values.assign(row + kV5ColorBegin, row + kV5ColorBegin + kV5ColorCount);
    detection.classes.number_values.assign(
      row + kV5NumberBegin, row + kV5NumberBegin + kV5NumberCount);
    double color_score = 0, number_score = 0;
    detection.classes.color_id =
      argmax(detection.classes.color_values.data(), kV5ColorCount, &color_score);
    detection.classes.number_id =
      argmax(detection.classes.number_values.data(), kV5NumberCount, &number_score);

    result.detections.push_back(std::move(detection));
  }

  return result;
}

NetworkDetections decode_yolo11_output(const cv::Mat & output, FrameKey key)
{
  NetworkDetections result;
  result.key = key;

  if (output.empty() || output.type() != CV_32F) return result;

  // 该分支真实输出是 [1, 4+类别+关键点, 锚点数]：行是通道，列是锚点。
  // 与既有 parse() 一致无条件转置，得到"每行一条检测"。
  // 不能用 rows<cols 之类的启发式判断方向——锚点数很少时会误判成已转置。
  cv::Mat rows;
  cv::transpose(output, rows);

  if (rows.cols <= 4 + kV11KeypointValues) return result;
  const int class_count = rows.cols - 4 - kV11KeypointValues;
  if (class_count <= 0) return result;

  result.detections.reserve(static_cast<std::size_t>(rows.rows));

  for (int r = 0; r < rows.rows; ++r) {
    const float * row = rows.ptr<float>(r);

    NetworkDetection detection;
    detection.classes.mapping_key = "armor_properties_v1";
    detection.id = static_cast<observation::ObservationId>(r) + 1;

    // 该分支直接取类别分数最大值作为置信度，未做 sigmoid：分数已是概率。
    double score = 0;
    const int class_id = argmax(row + 4, class_count, &score);
    detection.confidence = score;

    detection.classes.encoding = observation::ScoreEncoding::probabilities;
    detection.classes.class_values.assign(row + 4, row + 4 + class_count);
    detection.classes.class_id = class_id;

    const double cx = row[0], cy = row[1], w = row[2], h = row[3];

    std::array<core::PixelPoint, 4> corners{};
    for (int i = 0; i < kV11KeypointCount; ++i) {
      corners[i] = core::PixelPoint{row[4 + class_count + i * 2], row[4 + class_count + i * 2 + 1]};
    }
    // 该分支自己的点序约定：上左/上右/下右/下左。
    sort_keypoints_like_yolo11(corners);
    detection.geometry.corners = corners;
    detection.geometry.box = core::PixelBox{cx - 0.5 * w, cy - 0.5 * h, w, h};
    detection.geometry.center = mean_of(corners);

    result.detections.push_back(std::move(detection));
  }

  return result;
}

ImageDetections filter_image_detections(const ImageDetections & input, float score, float nms)
{
  ImageDetections result = input;
  result.detections.clear();
  std::vector<cv::Rect> boxes;
  std::vector<float> confidences;
  std::vector<std::size_t> source;
  for (std::size_t i = 0; i < input.detections.size(); ++i) {
    const auto & d = input.detections[i];
    const auto & b = d.geometry.box;
    if (!std::isfinite(d.confidence) || d.confidence < score ||
        !std::isfinite(b.x) || !std::isfinite(b.y) || !std::isfinite(b.width) ||
        !std::isfinite(b.height) || b.width <= 0 || b.height <= 0) continue;
    boxes.emplace_back(cvRound(b.x), cvRound(b.y), cvRound(b.width), cvRound(b.height));
    confidences.push_back(static_cast<float>(d.confidence));
    source.push_back(i);
  }
  std::vector<int> order, kept;
  for (std::size_t i = 0; i < boxes.size(); ++i) order.push_back(static_cast<int>(i));
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return confidences[a] > confidences[b]; });
  for (int i : order) {
    bool suppressed = false;
    for (int j : kept) {
      const double intersection = (boxes[i] & boxes[j]).area();
      const double total = static_cast<double>(boxes[i].area()) + boxes[j].area() - intersection;
      if (total > 0 && intersection / total > nms) { suppressed = true; break; }
    }
    if (!suppressed) kept.push_back(i);
  }
  for (int i : kept) result.detections.push_back(input.detections[source.at(i)]);
  return result;
}

}  // namespace auto_aim::roi
