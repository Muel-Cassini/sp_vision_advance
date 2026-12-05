#include "yolov5.hpp"

#include <fmt/chrono.h>
#include <yaml-cpp/yaml.h>

#include <filesystem>

#include "tasks/auto_aim/roi/network.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"

namespace auto_aim
{
namespace
{
// 原图坐标的四点，供不带 offset 语义的构造使用。
std::vector<cv::Point2f> roi_keypoints(const roi::ImageDetection & detection)
{
  std::vector<cv::Point2f> keypoints;
  keypoints.reserve(4);
  for (const auto & c : detection.geometry.corners) {
    keypoints.emplace_back(static_cast<float>(c.x), static_cast<float>(c.y));
  }
  return keypoints;
}

cv::Rect roi_box(const roi::ImageDetection & detection)
{
  const auto & b = detection.geometry.box;
  return cv::Rect(cvRound(b.x), cvRound(b.y), cvRound(b.width), cvRound(b.height));
}
}  // namespace

YOLOV5::YOLOV5(const std::string & config_path, bool debug)
: debug_(debug), detector_(config_path, false)
{
  auto yaml = YAML::LoadFile(config_path);

  model_path_ = yaml["yolov5_model_path"].as<std::string>();
  device_ = yaml["device"].as<std::string>();
  binary_threshold_ = yaml["threshold"].as<double>();
  min_confidence_ = yaml["min_confidence"].as<double>();
  int x = 0, y = 0, width = 0, height = 0;
  x = yaml["roi"]["x"].as<int>();
  y = yaml["roi"]["y"].as<int>();
  width = yaml["roi"]["width"].as<int>();
  height = yaml["roi"]["height"].as<int>();
  use_roi_ = yaml["use_roi"].as<bool>();
  use_traditional_ = yaml["use_traditional"].as<bool>();
  roi_ = cv::Rect(x, y, width, height);
  offset_ = cv::Point2f(x, y);

  save_path_ = "imgs";
  std::filesystem::create_directory(save_path_);
  auto model = core_.read_model(model_path_);
  ov::preprocess::PrePostProcessor ppp(model);
  auto & input = ppp.input();

  input.tensor()
    .set_element_type(ov::element::u8)
    .set_shape({1, 640, 640, 3})
    .set_layout("NHWC")
    .set_color_format(ov::preprocess::ColorFormat::BGR);

  input.model().set_layout("NCHW");

  input.preprocess()
    .convert_element_type(ov::element::f32)
    .convert_color(ov::preprocess::ColorFormat::RGB)
    .scale(255.0);

  // TODO: ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY)
  model = ppp.build();
  compiled_model_ = core_.compile_model(
    model, device_, ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY));
}

std::list<Armor> YOLOV5::detect(const cv::Mat & raw_img, int frame_count)
{
  if (raw_img.empty()) {
    tools::logger()->warn("Empty img!, camera drop!");
    return std::list<Armor>();
  }

  cv::Mat bgr_img;
  if (use_roi_) {
    if (roi_.width == -1) {  // -1 表示该维度不裁切
      roi_.width = raw_img.cols;
    }
    if (roi_.height == -1) {  // -1 表示该维度不裁切
      roi_.height = raw_img.rows;
    }
    bgr_img = raw_img(roi_);
  } else {
    bgr_img = raw_img;
  }

  auto x_scale = static_cast<double>(640) / bgr_img.rows;
  auto y_scale = static_cast<double>(640) / bgr_img.cols;
  auto scale = std::min(x_scale, y_scale);
  auto h = static_cast<int>(bgr_img.rows * scale);
  auto w = static_cast<int>(bgr_img.cols * scale);

  // preproces
  auto input = cv::Mat(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  auto roi = cv::Rect(0, 0, w, h);
  cv::resize(bgr_img, input(roi), {w, h});
  ov::Tensor input_tensor(ov::element::u8, {1, 640, 640, 3}, input.data);

  // infer
  auto infer_request = compiled_model_.create_infer_request();
  infer_request.set_input_tensor(input_tensor);
  infer_request.infer();

  // postprocess
  auto output_tensor = infer_request.get_output_tensor();
  auto output_shape = output_tensor.get_shape();
  cv::Mat output(output_shape[1], output_shape[2], CV_32F, output_tensor.data());

  return parse(scale, output, raw_img, frame_count);
}

std::list<Armor> YOLOV5::parse(
  double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count)
{
  // for each row: xywh + classess
  std::vector<int> color_ids, num_ids;
  std::vector<float> confidences;
  std::vector<cv::Rect> boxes;
  std::vector<std::vector<cv::Point2f>> armors_key_points;
  for (int r = 0; r < output.rows; r++) {
    double score = output.at<float>(r, 8);
    score = sigmoid(score);

    if (score < score_threshold_) continue;

    std::vector<cv::Point2f> armor_key_points;

    //颜色和类别独热向量
    cv::Mat color_scores = output.row(r).colRange(9, 13);     //color
    cv::Mat classes_scores = output.row(r).colRange(13, 22);  //num
    cv::Point class_id, color_id;
    int _class_id, _color_id;
    double score_color, score_num;
    cv::minMaxLoc(classes_scores, NULL, &score_num, NULL, &class_id);
    cv::minMaxLoc(color_scores, NULL, &score_color, NULL, &color_id);
    _class_id = class_id.x;
    _color_id = color_id.x;

    armor_key_points.push_back(
      cv::Point2f(output.at<float>(r, 0) / scale, output.at<float>(r, 1) / scale));
    armor_key_points.push_back(
      cv::Point2f(output.at<float>(r, 6) / scale, output.at<float>(r, 7) / scale));
    armor_key_points.push_back(
      cv::Point2f(output.at<float>(r, 4) / scale, output.at<float>(r, 5) / scale));
    armor_key_points.push_back(
      cv::Point2f(output.at<float>(r, 2) / scale, output.at<float>(r, 3) / scale));

    float min_x = armor_key_points[0].x;
    float max_x = armor_key_points[0].x;
    float min_y = armor_key_points[0].y;
    float max_y = armor_key_points[0].y;

    for (int i = 1; i < armor_key_points.size(); i++) {
      if (armor_key_points[i].x < min_x) min_x = armor_key_points[i].x;
      if (armor_key_points[i].x > max_x) max_x = armor_key_points[i].x;
      if (armor_key_points[i].y < min_y) min_y = armor_key_points[i].y;
      if (armor_key_points[i].y > max_y) max_y = armor_key_points[i].y;
    }

    cv::Rect rect(min_x, min_y, max_x - min_x, max_y - min_y);

    color_ids.emplace_back(_color_id);
    num_ids.emplace_back(_class_id);
    boxes.emplace_back(rect);
    confidences.emplace_back(score);
    armors_key_points.emplace_back(armor_key_points);
  }

  std::vector<int> indices;
  cv::dnn::NMSBoxes(boxes, confidences, score_threshold_, nms_threshold_, indices);

  std::list<Armor> armors;
  for (const auto & i : indices) {
    if (use_roi_) {
      armors.emplace_back(
        color_ids[i], num_ids[i], confidences[i], boxes[i], armors_key_points[i], offset_);
    } else {
      armors.emplace_back(color_ids[i], num_ids[i], confidences[i], boxes[i], armors_key_points[i]);
    }
  }

  tmp_img_ = bgr_img;
  for (auto it = armors.begin(); it != armors.end();) {
    if (!check_name(*it)) {
      it = armors.erase(it);
      continue;
    }

    if (!check_type(*it)) {
      it = armors.erase(it);
      continue;
    }
    // 使用传统方法二次矫正角点
    if (use_traditional_) detector_.detect(*it, bgr_img);

    it->center_norm = get_center_norm(bgr_img, it->center);
    ++it;
  }

  if (debug_) draw_detections(bgr_img, armors, frame_count);

  return armors;
}

bool YOLOV5::check_name(const Armor & armor) const
{
  auto name_ok = armor.name != ArmorName::not_armor;
  auto confidence_ok = armor.confidence > min_confidence_;

  // 保存不确定的图案，用于神经网络的迭代
  // if (name_ok && !confidence_ok) save(armor);

  return name_ok && confidence_ok;
}

bool YOLOV5::check_type(const Armor & armor) const
{
  auto name_ok = (armor.type == ArmorType::small)
                   ? (armor.name != ArmorName::one && armor.name != ArmorName::base)
                   : (armor.name != ArmorName::two && armor.name != ArmorName::sentry &&
                      armor.name != ArmorName::outpost);

  // 保存异常的图案，用于神经网络的迭代
  // if (!name_ok) save(armor);

  return name_ok;
}

cv::Point2f YOLOV5::get_center_norm(const cv::Mat & bgr_img, const cv::Point2f & center) const
{
  auto h = bgr_img.rows;
  auto w = bgr_img.cols;
  return {center.x / w, center.y / h};
}

void YOLOV5::draw_detections(
  const cv::Mat & img, const std::list<Armor> & armors, int frame_count) const
{
  auto detection = img.clone();
  tools::draw_text(detection, fmt::format("[{}]", frame_count), {10, 30}, {255, 255, 255});
  for (const auto & armor : armors) {
    auto info = fmt::format(
      "{:.2f} {} {} {}", armor.confidence, COLORS[armor.color], ARMOR_NAMES[armor.name],
      ARMOR_TYPES[armor.type]);
    tools::draw_points(detection, armor.points, {0, 255, 0});
    tools::draw_text(detection, info, armor.center, {0, 255, 0});
  }

  if (use_roi_) {
    cv::Scalar green(0, 255, 0);
    cv::rectangle(detection, roi_, green, 2);
  }
  cv::resize(detection, detection, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
  cv::imshow("detection", detection);
}

void YOLOV5::save(const Armor & armor) const
{
  auto file_name = fmt::format("{:%Y-%m-%d_%H-%M-%S}", std::chrono::system_clock::now());
  // fmt 10 不再隐式格式化枚举，显式取名字表中的字符串。
  auto img_path = fmt::format(
    "{}/{}_{}.jpg", save_path_, ARMOR_NAMES[static_cast<std::size_t>(armor.name)], file_name);
  cv::imwrite(img_path, tmp_img_);
}

double YOLOV5::sigmoid(double x)
{
  if (x > 0)
    return 1.0 / (1.0 + exp(-x));
  else
    return exp(x) / (1.0 + exp(x));
}

std::list<Armor> YOLOV5::postprocess(
  double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count)
{
  return parse(scale, output, bgr_img, frame_count);
}

roi::NetworkDetections YOLOV5::infer_and_decode_frame(const roi::PreparedNetworkInput & input)
{
  // 输入已由 prepare_network_input 缩放并补边到 640x640；此处不再裁切或第二次缩放。
  const auto & network_image = *input.bgr_u8_network_image;
  if (network_image.empty()) return roi::NetworkDetections{input.transform.key};

  ov::Tensor input_tensor(
    ov::element::u8, {1, 640, 640, 3}, const_cast<unsigned char *>(network_image.data));

  auto infer_request = compiled_model_.create_infer_request();
  infer_request.set_input_tensor(input_tensor);
  infer_request.infer();

  auto output_tensor = infer_request.get_output_tensor();
  auto output_shape = output_tensor.get_shape();
  // 真实输出为 [1, 25200, 22]；按行解释，行数即 anchor 数。
  cv::Mat output(
    static_cast<int>(output_shape[1]), static_cast<int>(output_shape[2]), CV_32F,
    output_tensor.data());

  auto decoded = roi::decode_yolov5_output(output, input.transform.key);
  decoded.definition.weights_key = model_path_;
  decoded.definition.keypoint_definition_key = "yolov5_four_keypoints_v1";
  return decoded;
}

std::list<Armor> YOLOV5::finish_frame_armors(
  const roi::ImageDetections & detections, const cv::Mat & original_image,
  observation::CornerRefinementPolicy refinement)
{
  // 角点已在原图坐标；使用原尺寸归一化，绝不叠加一次 use_roi_ 的 offset_。
  std::list<Armor> armors;
  for (const auto & detection : roi::filter_image_detections(
         detections, score_threshold_, nms_threshold_).detections) {
    const auto keypoints = roi_keypoints(detection);
    Armor armor(
      detection.classes.color_id, detection.classes.number_id,
      static_cast<float>(detection.confidence), roi_box(detection), keypoints,
      cv::Point2f(0, 0));  // 坐标已恢复，禁止二次平移

    if (!check_name(armor)) continue;
    if (!check_type(armor)) continue;

    // legacy_lightbar 才执行真实灯条修正；detector_only 保持网络真实点。
    if (refinement == observation::CornerRefinementPolicy::legacy_lightbar) {
      auto probe = armor;
      if (detector_.detect(probe, original_image)) armor = probe;
    }

    armor.center_norm = get_center_norm(original_image, armor.center);
    armor.observation_id = detection.id;
    armors.push_back(std::move(armor));
  }
  return armors;
}

roi::DetectionFrame YOLOV5::detect_frame(
  const cv::Mat & original_image, const roi::FrameContext & frame,
  const roi::DetectionPlan & plan, observation::CornerRefinementPolicy refinement)
{
  roi::DetectionFrame result;
  result.key = frame.key;

  const auto prepared = roi::prepare_network_input(original_image, frame, plan);
  if (!prepared.input.has_value()) {
    result.reason = prepared.reason;
    result.executed_mode = roi::DetectionMode::skip;
    return result;
  }

  // 一次推理，一次恢复。
  result.inference_count = 1;
  result.executed_mode = plan.mode;
  result.transform = prepared.input->transform;

  const auto decoded = infer_and_decode_frame(*prepared.input);

  // 只恢复一次：此后全部为原图坐标。
  const auto restored = roi::restore_to_original(decoded, prepared.input->transform);
  if (!restored.detections.has_value()) {
    result.reason = restored.reason;
    return result;
  }

  // evidence 保留恢复后的原图证据（含原始角点与类别），armors 是最终几何。
  result.evidence = restored.detections;
  result.coordinates = roi::CoordinateStatus::original_image;
  result.armors = finish_frame_armors(*restored.detections, original_image, refinement);
  auto & evidence = result.evidence->detections;
  evidence.erase(std::remove_if(evidence.begin(), evidence.end(), [&](const auto & detection) {
    return std::none_of(result.armors.begin(), result.armors.end(), [&](const auto & armor) {
      return armor.observation_id && *armor.observation_id == detection.id;
    });
  }), evidence.end());
  result.reason = roi::Reason::none;
  return result;
}

}  // namespace auto_aim