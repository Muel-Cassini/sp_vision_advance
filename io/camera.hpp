#ifndef IO__CAMERA_HPP
#define IO__CAMERA_HPP

#include <chrono>
#include "io/frame_delivery.hpp"
#include <memory>
#include <opencv2/opencv.hpp>
#include <string>

namespace io
{
class CameraBase
{
public:
  virtual ~CameraBase() = default;
  CaptureDelivery delivery;
  virtual void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) = 0;
};

class Camera
{
public:
  Camera(const std::string & config_path);
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp);
  void enable_corrected_delivery() { camera_->delivery.enable(); }
  std::optional<CapturedFrame> read_latest(auto_aim::core::TimePoint deadline) {
    return camera_->delivery.take_until(deadline);
  }

private:
  std::unique_ptr<CameraBase> camera_;
};

}  // namespace io

#endif  // IO__CAMERA_HPP