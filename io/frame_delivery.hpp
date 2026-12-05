#ifndef IO__FRAME_DELIVERY_HPP
#define IO__FRAME_DELIVERY_HPP
#include <memory>
#include "tasks/auto_aim/core/frame.hpp"
namespace cv { class Mat; }

namespace io
{
struct CapturedFrame
{
  auto_aim::core::FrameKey key;
  auto_aim::core::FrameTiming timing;
  // 独立拥有图像，不能引用已归还 SDK 的缓冲区。
  std::shared_ptr<const cv::Mat> original_image;
};
struct FrameDeliveryStats
{
  std::uint64_t published = 0, replaced_unprocessed = 0, consumed = 0;
};
// G1：相机保留最新帧；不能套到必须保留时间历史的 IMU 上。当前只声明。
class LatestFrameMailbox
{
public:
  LatestFrameMailbox();
  ~LatestFrameMailbox();
  LatestFrameMailbox(const LatestFrameMailbox &) = delete;
  LatestFrameMailbox & operator=(const LatestFrameMailbox &) = delete;
  void publish(CapturedFrame frame);
  std::optional<CapturedFrame> take_until(auto_aim::core::TimePoint deadline);
  FrameDeliveryStats statistics() const;
private:
  struct State;
  std::unique_ptr<State> state_;
};
// Capture-side adapter shared by real camera drivers and offline acceptance.
class CaptureDelivery
{
public:
  CaptureDelivery();
  ~CaptureDelivery();
  void enable(bool enabled = true);
  void begin_stream();
  bool publish(const cv::Mat &, auto_aim::core::TimePoint sdk_return_time);
  std::optional<CapturedFrame> take_until(auto_aim::core::TimePoint deadline);
private:
  struct State;
  std::unique_ptr<State> state_;
};
}  // namespace io
#endif
