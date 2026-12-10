#ifndef AUTO_AIM__MULTITHREAD__ASYNC_DETECTOR_HPP
#define AUTO_AIM__MULTITHREAD__ASYNC_DETECTOR_HPP

#include <atomic>
#include <chrono>
#include <cstddef>
#include <list>
#include <memory>
#include <string>
#include <thread>

#include <opencv2/core.hpp>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/thread_safe_queue.hpp"

namespace auto_aim
{
namespace multithread
{

// 上游 U 路径的可部署异步检测：采集、推理、跟踪三段解耦。
// 推理线程只持有一个独立 YOLO 实例，主线程只做 Decider/Tracker/Aimer/Shooter；
// 不共享 YOLO/Tracker，避免 Detector 内部缓冲与 EKF 的并发写。
struct AsyncInferenceConfig
{
  bool enabled = false;
  // 相机线程最多积压多少帧；满了丢旧帧，保证主线程拿到的是较新的画面。
  std::size_t queue_size = 4;
  // 结果年龄超过该值直接丢弃，不拿旧观测更新跟踪。
  double max_frame_age_ms = 80.0;
};

AsyncInferenceConfig load_async_inference_config(const std::string & config_path);

class AsyncDetector
{
public:
  AsyncDetector(
    const std::string & config_path, const AsyncInferenceConfig & config, bool debug = false);
  ~AsyncDetector();

  AsyncDetector(const AsyncDetector &) = delete;
  AsyncDetector & operator=(const AsyncDetector &) = delete;

  // 相机线程调用：拷贝图像所有权后立即返回，不阻塞采集。
  void push(cv::Mat img, std::chrono::steady_clock::time_point t);

  // 主线程调用：取一帧已完成结果；结果过旧会被丢弃并继续取下一帧。
  // 没有可用结果时返回 false，不阻塞。
  bool try_pop(std::list<Armor> & armors, std::chrono::steady_clock::time_point & t);

  void clear();
  std::size_t dropped_frames() const { return dropped_.load(); }

private:
  struct Frame
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point t;
  };
  struct Result
  {
    std::list<Armor> armors;
    std::chrono::steady_clock::time_point t;
  };

  YOLO yolo_;
  double max_frame_age_ms_;
  tools::ThreadSafeQueue<Frame, true> in_;
  tools::ThreadSafeQueue<Result, true> out_;
  std::atomic<bool> stop_{false};
  std::atomic<std::size_t> dropped_{0};
  std::thread worker_;

  void run();
};

}  // namespace multithread
}  // namespace auto_aim

#endif  // AUTO_AIM__MULTITHREAD__ASYNC_DETECTOR_HPP
