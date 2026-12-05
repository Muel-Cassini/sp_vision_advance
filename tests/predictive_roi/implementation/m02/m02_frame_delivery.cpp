// M02 主责验收：g1_latest_frame_delivery
//
// 测试计划原文：
//   "连发1/2/3未消费，取到3；替换统计正确，帧和SDK内存生命周期独立；保留 U 原行为"
//
// 关键证明：
//   - 连发三帧未消费，取到的是第 3 帧（最新优先）；
//   - replaced_unprocessed 统计正确；
//   - 图像数据独立（发布方释放后仍可读）；
//   - take_until 有截止时间，不永久阻塞。

#include <atomic>
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>

#include <opencv2/core.hpp>

#include "io/frame_delivery.hpp"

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

using auto_aim::core::Clock;
using auto_aim::core::TimePoint;

TimePoint ms_from_now(double ms)
{
  return Clock::now() + std::chrono::duration_cast<Clock::duration>(
                          std::chrono::duration<double, std::milli>(ms));
}

// 构造一个带独立图像拷贝的帧。value 写入图像，便于验证所有权。
io::CapturedFrame make_frame(std::uint64_t frame_id, int value)
{
  io::CapturedFrame frame;
  frame.key = auto_aim::core::FrameKey{1, frame_id};
  frame.timing.image_time = Clock::now();

  auto image = std::make_shared<cv::Mat>(8, 8, CV_8UC1, cv::Scalar(value));
  frame.original_image = image;
  return frame;
}

}  // namespace

int main()
{
  // -------------------------------------------------------------------
  // 1. 连发 3 帧未消费，取到第 3 帧
  // -------------------------------------------------------------------
  std::printf("1) publishing 1/2/3 without consuming yields frame 3\n");
  {
    io::LatestFrameMailbox mailbox;
    mailbox.publish(make_frame(1, 11));
    mailbox.publish(make_frame(2, 22));
    mailbox.publish(make_frame(3, 33));

    const auto taken = mailbox.take_until(ms_from_now(100.0));
    check(taken.has_value(), "a frame must be available");
    if (taken.has_value()) {
      check(
        taken->key.frame_id == 3, "must receive the LATEST frame (id=3), got id=" +
                                    std::to_string(taken->key.frame_id));
      check(
        taken->original_image && taken->original_image->at<uchar>(0, 0) == 33,
        "the delivered image must be the value published with frame 3");
    }

    const auto stats = mailbox.statistics();
    check(stats.published == 3, "published must count 3, got " + std::to_string(stats.published));
    check(
      stats.replaced_unprocessed == 2,
      "replaced_unprocessed must be 2 (frames 1 and 2 were overwritten), got " +
        std::to_string(stats.replaced_unprocessed));
    check(stats.consumed == 1, "consumed must be 1, got " + std::to_string(stats.consumed));
  }

  // -------------------------------------------------------------------
  // 2. 消费后再发布：不产生替换
  // -------------------------------------------------------------------
  std::printf("2) publishing after a consume does not count as a replacement\n");
  {
    io::LatestFrameMailbox mailbox;
    mailbox.publish(make_frame(1, 1));
    (void)mailbox.take_until(ms_from_now(100.0));

    mailbox.publish(make_frame(2, 2));
    const auto stats = mailbox.statistics();
    check(
      stats.replaced_unprocessed == 0,
      "after consuming, a new publish must not be counted as a replacement");
  }

  // -------------------------------------------------------------------
  // 3. 所有权独立：发布方释放后图像仍可读
  // -------------------------------------------------------------------
  std::printf("3) image ownership is independent of the publisher\n");
  {
    io::LatestFrameMailbox mailbox;

    // 在作用域内构造并发布；离开作用域后局部变量析构。
    {
      io::CapturedFrame frame;
      frame.key = auto_aim::core::FrameKey{2, 100};
      auto local_image = std::make_shared<cv::Mat>(4, 4, CV_8UC1, cv::Scalar(77));
      frame.original_image = local_image;
      mailbox.publish(std::move(frame));
      // local_image 与 frame 都在此处析构。
    }

    const auto taken = mailbox.take_until(ms_from_now(100.0));
    check(taken.has_value(), "frame must survive the publisher's scope");
    if (taken.has_value()) {
      check(taken->original_image != nullptr, "image pointer must be valid");
      check(
        taken->original_image->at<uchar>(0, 0) == 77,
        "image content must remain readable after the publisher released it");
    }
  }

  // -------------------------------------------------------------------
  // 4. 空邮箱：截止时间到达后返回 nullopt（不永久阻塞）
  // -------------------------------------------------------------------
  std::printf("4) empty mailbox returns nullopt at the deadline\n");
  {
    io::LatestFrameMailbox mailbox;
    const auto start = Clock::now();
    const auto taken = mailbox.take_until(ms_from_now(30.0));
    const auto elapsed_ms =
      std::chrono::duration<double, std::milli>(Clock::now() - start).count();

    check(!taken.has_value(), "an empty mailbox must time out with nullopt");
    check(
      elapsed_ms >= 25.0, "take_until must actually wait until near the deadline, waited " +
                            std::to_string(elapsed_ms) + "ms");
    check(
      elapsed_ms < 500.0, "take_until must not block far past the deadline, waited " +
                            std::to_string(elapsed_ms) + "ms");
  }

  // -------------------------------------------------------------------
  // 5. 已过期的截止时间：立即返回，不等待
  // -------------------------------------------------------------------
  std::printf("5) a deadline in the past returns immediately\n");
  {
    io::LatestFrameMailbox mailbox;
    const auto start = Clock::now();
    const auto taken = mailbox.take_until(Clock::now() - std::chrono::milliseconds(1));
    const auto elapsed_ms =
      std::chrono::duration<double, std::milli>(Clock::now() - start).count();

    check(!taken.has_value(), "past deadline must return nullopt");
    check(
      elapsed_ms < 50.0, "past deadline must not block, waited " + std::to_string(elapsed_ms) + "ms");
  }

  // -------------------------------------------------------------------
  // 6. 阻塞的消费者被新发布唤醒
  // -------------------------------------------------------------------
  std::printf("6) a blocked consumer is woken by a publish\n");
  {
    io::LatestFrameMailbox mailbox;
    std::atomic<bool> got_frame{false};
    std::atomic<std::uint64_t> got_id{0};

    std::thread consumer([&mailbox, &got_frame, &got_id] {
      const auto frame = mailbox.take_until(ms_from_now(500.0));
      if (frame.has_value()) {
        got_id = frame->key.frame_id;
        got_frame = true;
      }
    });

    // 让消费者先进入等待。
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    mailbox.publish(make_frame(42, 5));

    consumer.join();
    check(got_frame.load(), "the consumer must be woken by the publish");
    check(got_id.load() == 42, "the consumer must receive the published frame id");
  }

  // -------------------------------------------------------------------
  // 7. 析构唤醒等待者（不悬挂）
  // -------------------------------------------------------------------
  std::printf("7) destroying the mailbox wakes a waiting consumer\n");
  {
    std::atomic<bool> returned{false};

    // 关键：unique_ptr 本身只归主线程所有；线程只拿到裸指针。
    // 否则主线程 reset() 与线程读取该 unique_ptr 会构成真实数据竞争
    // （TSan 会报 unique_ptr.h 的 race），那是测试的数据传递问题，不是被测代码的问题。
    auto owned = std::make_unique<io::LatestFrameMailbox>();
    io::LatestFrameMailbox * mailbox = owned.get();

    std::thread consumer([mailbox, &returned] {
      // 邮箱为空，消费者会等到截止或被析构唤醒。
      (void)mailbox->take_until(ms_from_now(5000.0));
      returned = true;
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    owned.reset();  // 析构：必须唤醒并等消费者退出
    consumer.join();

    check(returned.load(), "destroying the mailbox must unblock the waiting consumer");
  }

  std::printf("m02_frame_delivery: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
