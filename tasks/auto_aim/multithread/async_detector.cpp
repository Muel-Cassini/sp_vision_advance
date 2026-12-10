#include "tasks/auto_aim/multithread/async_detector.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <utility>

#include "tools/logger.hpp"
#include "tools/yaml.hpp"

namespace auto_aim
{
namespace multithread
{

AsyncInferenceConfig load_async_inference_config(const std::string & config_path)
{
  AsyncInferenceConfig config;
  const auto yaml = tools::load(config_path);
  const auto node = yaml["async_inference"];
  if (!node) return config;

  if (node["enabled"]) config.enabled = node["enabled"].as<bool>();
  if (node["queue_size"]) config.queue_size = node["queue_size"].as<int>();
  if (node["max_frame_age_ms"]) config.max_frame_age_ms = node["max_frame_age_ms"].as<double>();

  config.queue_size = std::max<std::size_t>(1, std::min<std::size_t>(config.queue_size, 64));
  if (!(config.max_frame_age_ms > 0.0)) config.max_frame_age_ms = 80.0;
  return config;
}

AsyncDetector::AsyncDetector(
  const std::string & config_path, const AsyncInferenceConfig & config, bool debug)
: yolo_(config_path, debug),
  max_frame_age_ms_(config.max_frame_age_ms),
  in_(std::max<std::size_t>(1, config.queue_size), [this] { ++dropped_; }),
  out_(std::max<std::size_t>(1, config.queue_size), [this] { ++dropped_; }),
  worker_(&AsyncDetector::run, this)
{
}

AsyncDetector::~AsyncDetector()
{
  // 先放一个空帧唤醒可能阻塞在 in_.pop() 的推理线程，再置停止位；
  // 反过来会让 push() 提前返回，join 永远等不到唤醒。
  in_.push(Frame{});
  stop_ = true;
  if (worker_.joinable()) worker_.join();
}

void AsyncDetector::push(cv::Mat img, std::chrono::steady_clock::time_point t)
{
  if (stop_) return;
  // 队列满时丢旧帧（PopWhenFull=true），相机线程不被推理速度阻塞。
  in_.push(Frame{img.clone(), t});
}

bool AsyncDetector::try_pop(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point & t)
{
  while (true) {
    if (out_.empty()) return false;

    Result result;
    out_.pop(result);

    const double age_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - result.t)
        .count();
    if (age_ms > max_frame_age_ms_) {
      ++dropped_;
      continue;
    }

    armors = std::move(result.armors);
    t = result.t;
    return true;
  }
}

void AsyncDetector::clear()
{
  in_.clear();
  out_.clear();
}

void AsyncDetector::run()
{
  while (!stop_) {
    Frame frame;
    in_.pop(frame);
    if (stop_) break;
    if (frame.img.empty()) continue;

    try {
      auto armors = yolo_.detect(frame.img);
      out_.push(Result{std::move(armors), frame.t});
    } catch (const std::exception & e) {
      tools::logger()->warn("[AsyncDetector] inference failed: {}", e.what());
    }
  }
}

}  // namespace multithread
}  // namespace auto_aim
