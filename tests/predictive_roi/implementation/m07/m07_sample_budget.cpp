// M07 验收：g3_bounded_sample_collection / g3_sample_buffer_budget
//
// 核心命题：
//   - 禁用时不建目录、不占缓存；
//   - 磁盘字节 / 事件数 / 内存字节 / 帧数**同时**有界；
//   - 预算耗尽只丢样本，绝不阻塞主帧、绝不覆盖已有数据；
//   - 样本默认 unannotated，预测/高分不转真值。
#include <cstdio>
#include <unistd.h>
#include <filesystem>
#include <fstream>
#include <string>

#include <opencv2/opencv.hpp>

#include "tasks/auto_aim/roi/debug.hpp"
#include "tasks/auto_aim/roi/detection_frame.hpp"

namespace
{
int g_checks = 0;
int g_failures = 0;

void check(bool ok, const std::string & what)
{
  ++g_checks;
  if (!ok) {
    ++g_failures;
    std::printf("FAIL %s\n", what.c_str());
  }
}

std::size_t count_files(const std::filesystem::path & dir, const std::string & extension)
{
  std::size_t n = 0;
  std::error_code error;
  if (!std::filesystem::exists(dir, error)) return 0;
  for (const auto & entry : std::filesystem::directory_iterator(dir, error)) {
    if (!entry.is_regular_file()) continue;
    if (entry.path().extension() == extension) ++n;
  }
  return n;
}

auto_aim::core::FrameContext make_frame(std::uint64_t id, std::int64_t ms)
{
  auto_aim::core::FrameContext f;
  f.key.stream_epoch = 1;
  f.key.frame_id = id;
  f.original_size = {160, 120};
  f.timing.image_time = auto_aim::core::TimePoint{std::chrono::milliseconds(ms)};
  f.timing.meaning = auto_aim::core::TimestampMeaning::exposure_aligned;
  f.calibration_key = "standard3";
  f.pose.q_imubody_to_imuabs_wxyz = {1, 0, 0, 0};
  return f;
}

auto_aim::roi::DebugRecord make_record(std::uint64_t id, std::int64_t ms)
{
  auto_aim::roi::DebugRecord record;
  record.frame = make_frame(id, ms);
  record.weights_key = "synthetic_weights_v1";
  record.geometry_catalog_revision = "catalog_rev_1";
  record.configuration_revision = "cfg_1";
  record.session_key = "sess_budget";
  record.plan.key = record.frame.key;
  return record;
}

// 一个刻意"看起来像漏检"的检测帧，用于触发留样。
auto_aim::roi::DetectionFrame miss_detection(const auto_aim::core::FrameKey & key)
{
  auto_aim::roi::DetectionFrame d;
  d.key = key;
  d.executed_mode = auto_aim::roi::DetectionMode::full_search;
  d.reason = auto_aim::roi::Reason::sustained_miss;
  // armors 为空 + 非 skip 模式 → miss 触发。
  return d;
}

auto_aim::data::SessionMetadata make_session()
{
  auto_aim::data::SessionMetadata s;
  s.session_key = "sess_budget";
  s.camera_key = "cam_main";
  s.geometry_evidence_key = "synthetic_test_asset";
  s.split = auto_aim::data::DatasetSplit::validation;
  return s;
}

// 每个用例独占一个临时目录，结束后彻底删除。
struct TempDir
{
  std::filesystem::path path;
  explicit TempDir(const std::string & name)
  : path(std::filesystem::temp_directory_path() / ("m07_" + name + "_" + std::to_string(getpid())))
  {
    std::error_code error;
    std::filesystem::remove_all(path, error);
  }
  ~TempDir()
  {
    std::error_code error;
    std::filesystem::remove_all(path, error);
  }
};

}  // namespace

int main()
{
  using namespace auto_aim;

  std::printf("1) a disabled collector creates nothing at all\n");
  {
    TempDir dir("disabled");

    roi::SampleConfig config;
    config.enabled = false;
    config.output_directory = dir.path.string();
    config.max_total_bytes = 1 << 20;
    config.max_events = 100;
    config.max_buffer_bytes = 1 << 20;
    config.max_buffer_frames = 10;

    {
      roi::SampleCollector collector(config, make_session());
      const cv::Mat image(120, 160, CV_8UC3, cv::Scalar(1, 2, 3));
      const auto frame = make_frame(1, 1000);
      collector.consider(image, miss_detection(frame.key), make_record(1, 1000));
      collector.flush();

      const auto stats = collector.statistics();
      check(stats.saved_events == 0, "a disabled collector saves nothing");
      check(stats.buffered_frames == 0, "and buffers nothing");
      check(stats.disk_bytes == 0, "and writes no bytes");
    }

    check(
      !std::filesystem::exists(dir.path),
      "the output directory must NOT be created when sampling is disabled");
  }

  std::printf("2) an enabled collector writes the original image and metadata\n");
  {
    TempDir dir("enabled");

    roi::SampleConfig config;
    config.enabled = true;
    config.output_directory = dir.path.string();
    config.max_total_bytes = 1 << 22;
    config.max_events = 100;
    config.max_buffer_bytes = 1 << 22;
    config.max_buffer_frames = 10;

    {
      roi::SampleCollector collector(config, make_session());
      const cv::Mat image(120, 160, CV_8UC3, cv::Scalar(10, 20, 30));
      const auto frame = make_frame(2, 1100);
      collector.consider(image, miss_detection(frame.key), make_record(2, 1100));
      collector.flush();

      const auto stats = collector.statistics();
      check(stats.saved_events == 1, "exactly one event is saved");
      check(stats.disk_bytes > 0, "and bytes were actually written");
      check(stats.dropped_events == 0, "with no drops");
    }

    check(std::filesystem::exists(dir.path), "the directory exists");
    check(count_files(dir.path, ".png") == 1, "one PNG is present");
    check(count_files(dir.path, ".json") == 1, "one JSON sidecar is present");

    // 元数据必须自称 unannotated。
    for (const auto & entry : std::filesystem::directory_iterator(dir.path)) {
      if (entry.path().extension() != ".json") continue;
      std::ifstream in(entry.path());
      const std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
      check(
        content.find("\"annotation\":\"unannotated\"") != std::string::npos,
        "the sample declares itself unannotated; no predicted label becomes truth");
      check(
        content.find("\"original_hash\":\"") != std::string::npos,
        "the original image hash is recorded for traceability");
      check(
        content.find("\"session_key\":\"sess_budget\"") != std::string::npos,
        "and the session key");
      check(
        content.find("\"split\":\"validation\"") != std::string::npos,
        "and the dataset split");
    }
  }

  std::printf("3) the event budget stops collection instead of growing forever\n");
  {
    TempDir dir("events");

    roi::SampleConfig config;
    config.enabled = true;
    config.output_directory = dir.path.string();
    config.max_total_bytes = 1 << 22;
    config.max_events = 3;
    config.max_buffer_bytes = 1 << 22;
    config.max_buffer_frames = 100;

    roi::SampleCollector collector(config, make_session());
    const cv::Mat image(60, 80, CV_8UC3, cv::Scalar(5, 5, 5));

    for (int i = 0; i < 10; ++i) {
      const auto frame = make_frame(static_cast<std::uint64_t>(10 + i), 1000 + i * 16);
      collector.consider(image, miss_detection(frame.key), make_record(10 + i, 1000 + i * 16));
      collector.flush();
    }

    const auto stats = collector.statistics();
    check(stats.saved_events <= 3, "no more events than the configured maximum");
    check(stats.dropped_events > 0, "and the excess is recorded as drops, not silently ignored");
    check(count_files(dir.path, ".png") <= 3, "no more than 3 PNG files on disk");
  }

  std::printf("4) the disk byte budget stops writes even with unlimited events\n");
  {
    TempDir dir("bytes");

    roi::SampleConfig config;
    config.enabled = true;
    config.output_directory = dir.path.string();
    // 只够放一两张 160x120 PNG。
    config.max_total_bytes = 800;
    config.max_events = 1000;
    config.max_buffer_bytes = 1 << 22;
    config.max_buffer_frames = 100;

    roi::SampleCollector collector(config, make_session());
    const cv::Mat image(120, 160, CV_8UC3, cv::Scalar(200, 100, 50));

    for (int i = 0; i < 20; ++i) {
      const auto frame = make_frame(static_cast<std::uint64_t>(30 + i), 2000 + i * 16);
      collector.consider(image, miss_detection(frame.key), make_record(30 + i, 2000 + i * 16));
      collector.flush();
    }

    const auto stats = collector.statistics();
    check(stats.disk_bytes <= 800, "written bytes never exceed the configured disk budget");
    check(
      stats.dropped_events > 0,
      "once the disk budget is exhausted, further samples are dropped and counted");

    std::uint64_t actual = 0;
    for (const auto & entry : std::filesystem::directory_iterator(dir.path)) {
      if (entry.is_regular_file()) actual += static_cast<std::uint64_t>(entry.file_size());
    }
    // Both image and metadata must fit the same actual disk budget.
    check(actual <= config.max_total_bytes && actual == stats.disk_bytes,
      "all PNG and metadata bytes obey the actual configured hard budget");
  }

  std::printf("5) the frame budget bounds the in-memory buffer\n");
  {
    TempDir dir("frames");

    roi::SampleConfig config;
    config.enabled = true;
    config.output_directory = dir.path.string();
    config.max_total_bytes = 1 << 22;
    config.max_events = 1000;
    config.max_buffer_bytes = 1 << 22;
    config.max_buffer_frames = 2;

    roi::SampleCollector collector(config, make_session());
    const cv::Mat image(120, 160, CV_8UC3, cv::Scalar(7, 7, 7));

    // 不 flush：全部先进缓存。
    for (int i = 0; i < 10; ++i) {
      const auto frame = make_frame(static_cast<std::uint64_t>(50 + i), 3000 + i * 16);
      collector.consider(image, miss_detection(frame.key), make_record(50 + i, 3000 + i * 16));
    }

    const auto stats = collector.statistics();
    check(stats.buffered_frames <= 2, "the buffer never holds more frames than the limit");
    check(stats.dropped_frames > 0, "the evicted frames are counted as dropped");

    // flush 之后缓存必须清空。
    collector.flush();
    check(collector.statistics().buffered_frames == 0, "flush empties the buffer");
  }

  std::printf("6) the memory byte budget bounds the buffer independently\n");
  {
    TempDir dir("membytes");

    roi::SampleConfig config;
    config.enabled = true;
    config.output_directory = dir.path.string();
    config.max_total_bytes = 1 << 22;
    config.max_events = 1000;
    // 一帧 160x120x3 = 57600 字节；给 70000 只够放一帧。
    config.max_buffer_bytes = 70000;
    config.max_buffer_frames = 100;

    roi::SampleCollector collector(config, make_session());
    const cv::Mat image(120, 160, CV_8UC3, cv::Scalar(3, 3, 3));

    for (int i = 0; i < 5; ++i) {
      const auto frame = make_frame(static_cast<std::uint64_t>(70 + i), 4000 + i * 16);
      collector.consider(image, miss_detection(frame.key), make_record(70 + i, 4000 + i * 16));
    }

    const auto stats = collector.statistics();
    check(stats.buffered_bytes <= 70000, "buffered bytes never exceed the memory budget");
    check(stats.buffered_frames <= 1, "so at most one frame fits");
    check(stats.dropped_frames > 0, "the rest are counted as dropped");
  }

  std::printf("7) frames without a sampling trigger are not collected\n");
  {
    TempDir dir("notrigger");

    roi::SampleConfig config;
    config.enabled = true;
    config.output_directory = dir.path.string();
    config.max_total_bytes = 1 << 22;
    config.max_events = 100;
    config.max_buffer_bytes = 1 << 22;
    config.max_buffer_frames = 100;

    roi::SampleCollector collector(config, make_session());
    const cv::Mat image(120, 160, CV_8UC3, cv::Scalar(9, 9, 9));

    roi::DetectionFrame healthy;
    healthy.key = make_frame(90, 5000).key;
    healthy.executed_mode = roi::DetectionMode::predicted_roi;
    healthy.reason = roi::Reason::none;
    // 有装甲且无拒绝 → 无触发。

    Armor armor(10, 0.99f, cv::Rect(10, 10, 40, 30), std::vector<cv::Point2f>{
      {10, 10}, {50, 10}, {50, 40}, {10, 40}});
    armor.observation_id = 1;
    healthy.armors.push_back(armor);

    collector.consider(image, healthy, make_record(90, 5000));
    collector.flush();

    const auto stats = collector.statistics();
    check(stats.saved_events == 0, "a healthy frame is not sampled");
    check(stats.dropped_frames == 0, "and is not counted as a drop either");
  }

  std::printf("8) an enabled collector without a session key refuses to write\n");
  {
    TempDir dir("nosession");

    roi::SampleConfig config;
    config.enabled = true;
    config.output_directory = dir.path.string();
    config.max_total_bytes = 1 << 22;
    config.max_events = 10;
    config.max_buffer_bytes = 1 << 22;
    config.max_buffer_frames = 10;

    auto session = make_session();
    session.session_key.clear();  // 无会话标识

    roi::SampleCollector collector(config, session);
    const cv::Mat image(60, 80, CV_8UC3, cv::Scalar(1, 1, 1));
    const auto frame = make_frame(100, 6000);
    collector.consider(image, miss_detection(frame.key), make_record(100, 6000));
    collector.flush();

    check(
      collector.statistics().saved_events == 0,
      "an unidentified session must not produce untraceable samples");
    check(!std::filesystem::exists(dir.path), "and must not create the output directory");
  }

  std::printf("9) the event throttle suppresses bursts\n");
  {
    TempDir dir("throttle");

    roi::SampleConfig config;
    config.enabled = true;
    config.output_directory = dir.path.string();
    config.max_total_bytes = 1 << 22;
    config.max_events = 100;
    config.max_buffer_bytes = 1 << 22;
    config.max_buffer_frames = 100;
    config.min_event_interval = core::Seconds{0.1};  // 100ms 内不重复留样

    roi::SampleCollector collector(config, make_session());
    const cv::Mat image(60, 80, CV_8UC3, cv::Scalar(2, 2, 2));

    // 5 帧，间隔 10ms：只有第一帧应通过节流。
    for (int i = 0; i < 5; ++i) {
      const auto frame = make_frame(static_cast<std::uint64_t>(110 + i), 7000 + i * 10);
      collector.consider(image, miss_detection(frame.key), make_record(110 + i, 7000 + i * 10));
    }
    collector.flush();

    const auto stats = collector.statistics();
    check(stats.saved_events == 1, "only the first frame in the window is saved");
    check(stats.dropped_events >= 4, "the throttled ones are counted as dropped events");
  }

  std::printf("10) pre-existing user files are never overwritten or deleted\n");
  {
    TempDir dir("preserve");
    std::error_code error;
    std::filesystem::create_directories(dir.path, error);
    const auto user_file = dir.path / "user_notes.txt";
    {
      std::ofstream out(user_file);
      out << "do not touch";
    }

    roi::SampleConfig config;
    config.enabled = true;
    config.output_directory = dir.path.string();
    config.max_total_bytes = 1 << 22;
    config.max_events = 10;
    config.max_buffer_bytes = 1 << 22;
    config.max_buffer_frames = 10;

    {
      roi::SampleCollector collector(config, make_session());
      const cv::Mat image(60, 80, CV_8UC3, cv::Scalar(4, 4, 4));
      const auto frame = make_frame(200, 8000);
      collector.consider(image, miss_detection(frame.key), make_record(200, 8000));
      collector.flush();
    }

    check(std::filesystem::exists(user_file), "the user's own file must still exist");
    std::ifstream in(user_file);
    const std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    check(content == "do not touch", "and be byte-identical");
  }

  std::printf("m07_sample_budget: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
