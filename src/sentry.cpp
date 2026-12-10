#include <fmt/core.h>

#include <atomic>
#include <chrono>
#include <list>
#include <utility>
#include <memory>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "io/cboard.hpp"
#include "io/ros2/ros2.hpp"
#include "io/usbcamera/usbcamera.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/multithread/async_detector.hpp"
#include "tasks/auto_aim/runtime/frame_processor.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/omniperception/decider.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/recorder.hpp"

using namespace std::chrono;
namespace core = auto_aim::core;

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/sentry.yaml | 位置参数，yaml配置文件路径 }";

namespace
{
// 相机时间戳与 core::Clock 同为 steady_clock；这里只做类型转换，不做时间对齐。
core::TimePoint to_core_time(std::chrono::steady_clock::time_point t)
{
  return core::TimePoint(t.time_since_epoch());
}
}  // namespace

int main(int argc, char * argv[])
{
  tools::Exiter exiter;
  tools::Plotter plotter;
  tools::Recorder recorder;

  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>(0);

  io::ROS2 ros2;
  io::CBoard cboard(config_path);
  io::Camera camera(config_path);
  io::Camera back_camera("configs/camera.yaml");
  io::USBCamera usbcam1("video0", config_path);
  io::USBCamera usbcam2("video2", config_path);

  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Aimer aimer(config_path);
  auto_aim::Shooter shooter(config_path);

  omniperception::Decider decider(config_path);

  // 启动期一次：配置不可变、组合校验一次。解析/组合错误显式退出，
  // 不用默认值把未验证的路径"启用"起来。
  std::shared_ptr<const auto_aim::runtime::RuntimeConfig> config;
  try {
    config = auto_aim::runtime::load_runtime_config(config_path);
  } catch (const std::exception & e) {
    tools::logger()->error("[sentry] failed to load runtime config: {}", e.what());
    return 1;
  }
  const auto issues =
    auto_aim::runtime::validate_runtime_config(*config, yolo.roi_capabilities());
  if (!issues.empty()) {
    for (const auto & issue : issues) {
      tools::logger()->error("[sentry] config issue at {}: {}", issue.field, issue.message);
    }
    return 1;
  }

  // 唯一 corrected 逐帧编排入口：资格→只读 ROI→一次检测→过滤→一次跟踪→控制。
  auto_aim::runtime::FrameProcessor processor(yolo, tracker, solver, decider, aimer, shooter);

  for (const auto & issue : processor.prepare_assets(*config)) {
    tools::logger()->error("[sentry] asset issue at {}: {}", issue.field, issue.message);
    return 1;
  }

  const bool corrected = config->pipeline.profile == core::ExecutionProfile::corrected_baseline;
  if (corrected) camera.enable_corrected_delivery();

  // U 路径可选异步：采集线程只负责取帧，推理线程只持有独立 YOLO，
  // 主线程继续做 Decider/Tracker/Aimer/Shooter。corrected 路径暂保持同步，
  // 等 C/R 资产确认后再把 prepare/finish 接进同一队列。
  auto_aim::multithread::AsyncInferenceConfig async_config;
  bool async_u = false;
  if (!corrected) {
    async_config = auto_aim::multithread::load_async_inference_config(config_path);
    async_u = async_config.enabled;
  }
  std::unique_ptr<auto_aim::multithread::AsyncDetector> async_detector;
  std::atomic<bool> capture_quit{false};
  std::thread capture_thread;
  if (async_u) {
    try {
      async_detector = std::make_unique<auto_aim::multithread::AsyncDetector>(
        config_path, async_config, false);
    } catch (const std::exception & e) {
      // 第二个模型加载失败时退回同步 U，不因为异步优化让整机起不来。
      tools::logger()->error("[sentry] async detector init failed, fallback to sync: {}", e.what());
      async_u = false;
    }
  }
  if (async_u) {
    capture_thread = std::thread([&] {
      while (!capture_quit.load() && !exiter.exit()) {
        cv::Mat image;
        std::chrono::steady_clock::time_point t;
        camera.read(image, t);
        async_detector->push(std::move(image), t);
      }
    });
    tools::logger()->info(
      "[sentry] U-path async detector enabled (queue={}, max_age={:.0f}ms)",
      async_config.queue_size, async_config.max_frame_age_ms);
  }

  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;
  auto last_command_time = steady_clock::now();
  auto fps_started = steady_clock::now();
  std::size_t fps_frames = 0;

  while (!exiter.exit()) {
    std::optional<io::CapturedFrame> captured;
    if (corrected) {
      captured = camera.read_latest(steady_clock::now() + 100ms);
      if (!captured) { cboard.send({false, false, 0, 0}); continue; }
      img = *captured->original_image;
      timestamp = captured->timing.recorded_timestamp;
    } else if (!async_u) camera.read(img, timestamp);
    decider.get_invincible_armor(ros2.subscribe_enemy_status());
    if (config->pipeline.profile == core::ExecutionProfile::upstream_reference) {
      std::list<auto_aim::Armor> armors;
      if (async_u) {
        bool got = false;
        while (!exiter.exit() && !got) {
          got = async_detector->try_pop(armors, timestamp);
          if (!got) {
            // 推理线程长时间没有产出时主动发“不控制”，避免下位机保持上一帧旧角。
            if (steady_clock::now() - last_command_time > 100ms) {
              cboard.send({false, false, 0, 0});
              last_command_time = steady_clock::now();
            }
            std::this_thread::sleep_for(2ms);
          }
        }
        if (!got) break;
      } else {
        armors = yolo.detect(img);
      }
      solver.set_R_gimbal2world(cboard.imu_at(timestamp - 1ms));
      const auto gimbal = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);
      decider.armor_filter(armors);
      decider.set_priority(armors);
      auto targets = tracker.track(armors, timestamp);
      auto command = tracker.state() == "lost"
        ? decider.decide(yolo, gimbal, usbcam1, usbcam2, back_camera)
        : aimer.aim_legacy_reference(targets, timestamp, cboard.bullet_speed, cboard.shoot_mode);
      command.shoot = shooter.shoot(command, aimer, targets, gimbal);
      cboard.send(command);
      last_command_time = steady_clock::now();
      if (async_u) {
        ++fps_frames;
        const auto now = steady_clock::now();
        if (now - fps_started >= 1s) {
          const double seconds = std::chrono::duration<double>(now - fps_started).count();
          tools::logger()->info(
            "[sentry] U async fps={:.1f} dropped={}", fps_frames / seconds,
            async_detector->dropped_frames());
          fps_frames = 0;
          fps_started = now;
        }
      }
      ros2.publish(decider.get_target_info(armors, targets));
      continue;
    }
    const auto timing = core::make_frame_timing(
      timestamp, timestamp, core::TimestampMeaning::host_sdk_return, config->timing);
    const auto query = core::make_imu_query(
      timing, config->timing, config->pipeline.frame_policy.observation_time_policy);
    std::optional<io::ImuAlignment> alignment;
    if (query) alignment = cboard.imu_at_with_metadata(
      query->imu_host_query_time, steady_clock::now() + 5ms);
    const auto pose = query
      ? core::make_aligned_pose(alignment ? &*alignment : nullptr, *query, config->timing)
      : core::AlignedPose{};
    const auto & components = pose.q_imubody_to_imuabs_wxyz;
    const Eigen::Quaterniond q(components[0], components[1], components[2], components[3]);

    /// 自瞄核心逻辑：状态与坐标系仍由 Solver 维护，Aimer/Tracker 行为不变。
    solver.set_R_gimbal2world(q);

    Eigen::Vector3d gimbal_pos = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);

    auto_aim::runtime::FrameRequest request;
    request.frame.key = captured->key;
    request.frame.original_size = core::ImageSize{img.cols, img.rows};
    request.frame.timing = timing;
    request.frame.pose = pose;
    request.frame.calibration_key = "standard3";
    request.original_image = std::make_shared<cv::Mat>(img);
    request.config = config;
    request.processing_time = steady_clock::now();
    request.control_environment.bullet_speed_m_s = cboard.bullet_speed;
    request.control_environment.gimbal_ypr_rad = {
      gimbal_pos.x(), gimbal_pos.y(), gimbal_pos.z()};
    request.control_environment.predict_to_now = true;
    request.control_environment.shoot_mode_key = cboard.shoot_mode == io::left_shoot
      ? "left_shoot" : cboard.shoot_mode == io::right_shoot ? "right_shoot" : "both_shoot";

    auto_aim::runtime::ProcessedFrame processed = processor.process(request);

    io::Command command = processed.command;

    auto_aim::runtime::ControlInput final_input;
    final_input.frame = request.frame;
    final_input.eligibility = processed.eligibility;
    final_input.feedback = processed.feedback;
    final_input.estimate = processed.estimate;
    final_input.output_time = steady_clock::now();

    /// 全向感知逻辑：继承本次处理结果，已跳过帧不能重新获得控制。
    const bool recovery_permitted = auto_aim::runtime::allow_recovery_control(
      final_input, config->pipeline.frame_policy);
    if (tracker.state() == "lost" && recovery_permitted) {
      command = decider.decide(yolo, gimbal_pos, usbcam1, usbcam2, back_camera);
    }

    /// 发射逻辑
    // FrameProcessor already evaluated Shooter and enforced this frame's permission.
    if (!processed.control.allow_shoot_evaluation) command.shoot = false;

    final_input.output_time = steady_clock::now();
    const auto current_eligibility = core::evaluate_frame(request.frame, {},
      config->pipeline.frame_policy, final_input.output_time);
    if (!current_eligibility.allow_state_update)
      final_input.eligibility = current_eligibility;
    const auto final_permission = auto_aim::runtime::evaluate_control_input(
      final_input, config->pipeline.geometry, config->control);
    const bool final_recovery = recovery_permitted && tracker.state() == "lost" &&
      auto_aim::runtime::allow_recovery_control(final_input, config->pipeline.frame_policy);
    if (!final_permission.allow_aim && !final_recovery) command = {false, false, 0, 0};
    if (!final_permission.allow_shoot_evaluation) command.shoot = false;
    cboard.send(command);
    processor.flush_samples();

    /// ROS2通信
    Eigen::Vector4d target_info = decider.get_target_info(processed.armors, processed.targets);
    ros2.publish(target_info);
  }

  capture_quit = true;
  if (capture_thread.joinable()) capture_thread.join();
  return 0;
}
