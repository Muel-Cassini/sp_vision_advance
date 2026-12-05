// M02 实现：最新帧邮箱。
//
// 契约依据：
//   提示词 1：邮箱**拥有独立图像数据**；处理不过来时替换未消费帧；
//             明确 SDK 归还/Mat 浅拷贝的生命周期；wait 有截止时间，
//             取消/关闭行为，有限缓存，避免忙等。
//   契约 6：主检测每帧最多一次。邮箱只负责"交付最新帧"，不做去重决策。
//
// 所有权要点：
//   CapturedFrame::original_image 是 shared_ptr<const cv::Mat>。
//   发布方必须在 SDK 归还缓冲区**之前**把数据放进独立 Mat
//   （深拷贝），再构造 shared_ptr 移交。邮箱拿到 shared_ptr 后
//   即持有该图像的共同所有权，即使发布方析构也不会悬空。

#include "frame_delivery.hpp"

#include <chrono>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <optional>

#include <opencv2/core.hpp>

namespace io
{
struct LatestFrameMailbox::State
{
  mutable std::mutex mutex;
  std::condition_variable frame_available;
  std::optional<CapturedFrame> slot;

  // 关闭后 take_until 立即返回空，不再等待。
  bool closed = false;

  FrameDeliveryStats stats;

  // 逻辑时钟：每发布一帧递增，用于条件变量谓词，避免虚假唤醒误判。
  std::uint64_t publish_sequence = 0;

  // 在途 take_until 计数：析构必须等它归零，否则会 use-after-free。
  std::size_t active_waiters = 0;
  std::condition_variable shutdown_complete;
};

LatestFrameMailbox::LatestFrameMailbox() : state_(std::make_unique<State>()) {}

LatestFrameMailbox::~LatestFrameMailbox()
{
  // 析构顺序至关重要：
  //   若只置 closed 后立即销毁 state_，被唤醒的等待线程会在返回途中
  //   访问已释放的 State（use-after-free）。因此这里：
  //     1) 置 closed 并唤醒所有等待者；
  //     2) **等待所有在途 take_until 退出**；
  //     3) 才允许 state_ 被销毁（由 unique_ptr 在函数返回后完成）。
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->closed = true;
  }
  state_->frame_available.notify_all();

  // 等待在途调用者全部离开临界区（active_waiters 归零）。
  std::unique_lock<std::mutex> lock(state_->mutex);
  state_->shutdown_complete.wait(lock, [this] { return state_->active_waiters == 0; });
}

void LatestFrameMailbox::publish(CapturedFrame frame)
{
  {
    std::lock_guard<std::mutex> lock(state_->mutex);

    if (state_->closed) return;

    // 未消费帧被新帧替换：这是"最新优先"策略的必然代价，必须计数。
    if (state_->slot.has_value()) ++state_->stats.replaced_unprocessed;

    state_->slot = std::move(frame);
    ++state_->stats.published;
    ++state_->publish_sequence;
  }
  // 锁外通知，减少等待者被唤醒后再次阻塞的概率。
  state_->frame_available.notify_one();
}

std::optional<CapturedFrame> LatestFrameMailbox::take_until(auto_aim::core::TimePoint deadline)
{
  std::unique_lock<std::mutex> lock(state_->mutex);

  // 在途计数 +1：析构会等它归零后才释放 State。
  ++state_->active_waiters;

  // 无论从哪条路径返回，都必须 -1 并通知析构方。
  struct WaiterGuard
  {
    State * state;
    std::unique_lock<std::mutex> & lock;
    ~WaiterGuard()
    {
      --state->active_waiters;
      lock.unlock();
      state->shutdown_complete.notify_all();
    }
  } guard{state_.get(), lock};

  // 已关闭：立即返回，不等待。
  if (state_->closed) return std::nullopt;

  // 谓词：有帧可取，或邮箱已关闭。截止时间由 cv 负责，避免忙等。
  const bool ready = state_->frame_available.wait_until(
    lock, deadline, [this] { return state_->slot.has_value() || state_->closed; });

  if (!ready) return std::nullopt;   // 截止时间到
  if (state_->closed) return std::nullopt;
  if (!state_->slot.has_value()) return std::nullopt;

  CapturedFrame frame = std::move(*state_->slot);
  state_->slot.reset();
  ++state_->stats.consumed;
  return frame;
}

FrameDeliveryStats LatestFrameMailbox::statistics() const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->stats;
}

struct CaptureDelivery::State
{
  std::mutex mutex;
  bool enabled = false;
  std::uint64_t epoch = 0, frame_id = 0;
  LatestFrameMailbox mailbox;
};
namespace { std::atomic<std::uint64_t> next_capture_epoch{1}; }
CaptureDelivery::CaptureDelivery() : state_(std::make_unique<State>()) { begin_stream(); }
CaptureDelivery::~CaptureDelivery() = default;
void CaptureDelivery::enable(bool enabled)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->enabled = enabled;
}
void CaptureDelivery::begin_stream()
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->epoch = next_capture_epoch.fetch_add(1);
  state_->frame_id = 0;
  (void)state_->mailbox.take_until(auto_aim::core::Clock::now());
}
bool CaptureDelivery::publish(const cv::Mat & image, auto_aim::core::TimePoint captured)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  if (!state_->enabled) return false;
  if (image.empty()) return true;
  CapturedFrame frame;
  frame.key = {state_->epoch, ++state_->frame_id};
  frame.timing.recorded_timestamp = captured;
  frame.timing.host_receive_time = captured;
  frame.timing.image_time = captured;
  frame.timing.meaning = auto_aim::core::TimestampMeaning::host_sdk_return;
  frame.original_image = std::make_shared<const cv::Mat>(image.clone());
  state_->mailbox.publish(std::move(frame));
  return true;
}
std::optional<CapturedFrame> CaptureDelivery::take_until(auto_aim::core::TimePoint deadline)
{
  return state_->mailbox.take_until(deadline);
}
}  // namespace io
