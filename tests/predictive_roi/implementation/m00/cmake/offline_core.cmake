# M00 离线核心目标（阶段3）
#
# 目的：建立一个**真正可链接、可运行**的算法核心库，用于本机与 CI 的离线测试。
#
# 设计约束（CONTRACT_DECISIONS v1 / 提示词要求 7、8）：
#   - 绝不伪造平台：不提供假 linux/can.h、不改 arm64 架构判断、不 stub 厂商 SDK。
#   - 硬件接入（SocketCAN / 海康 / 迈德威视 / ROS2）完全不进入本目标；
#     它们仍在 io 目标里，只在真实 Linux 目标机上构建。
#   - 核心目标只含纯算法与配置：检测后处理、PnP、状态估计、关联、配置解析。
#   - G4 可选能力默认不编译；请求启用时由 validate_* 拒绝，而不是链接空实现。
#
# 本文件由 tests/predictive_roi/implementation/m00/CMakeLists.txt include，
# 也可被集成入口单独 include 以复用同一份源清单。

# ---------------------------------------------------------------------------
# 核心源清单：只列**已验证在本机可编译**的文件。
# 任何需要 Linux CAN / 厂商 SDK / ROS2 的源都不得出现在这里。
# ---------------------------------------------------------------------------
set(M00_OFFLINE_CORE_SOURCES
  # --- 配置解析（M00 自有） ---
  "${M00_REPO}/tasks/auto_aim/roi/config.cpp"
  "${M00_REPO}/tasks/auto_aim/runtime/configuration.cpp"
  "${M00_REPO}/tasks/auto_aim/roi/network.cpp"
  "${M00_REPO}/tasks/auto_aim/roi/transform.cpp"

  # --- 原算法：几何/状态/追踪/分类（无硬件依赖） ---
  "${M00_REPO}/tasks/auto_aim/armor.cpp"
  "${M00_REPO}/tasks/auto_aim/solver.cpp"
  "${M00_REPO}/tasks/auto_aim/target.cpp"
  "${M00_REPO}/tasks/auto_aim/tracker.cpp"
  "${M00_REPO}/tasks/auto_aim/voter.cpp"
  # 配置校验器唯一实现所在的模块 TU；不能为了链接方便重写校验规则。
  "${M00_REPO}/tasks/auto_aim/roi/uncertainty.cpp"
  "${M00_REPO}/tasks/auto_aim/observation/quality.cpp"
  "${M00_REPO}/tasks/auto_aim/observation/geometry_resolver.cpp"

  # --- 共享纯核心：估计传播/枚举、几何、事务 ---
  "${M00_REPO}/tasks/auto_aim/core/estimate.cpp"
  "${M00_REPO}/tasks/auto_aim/core/geometry.cpp"
  "${M00_REPO}/tasks/auto_aim/core/transaction.cpp"
  "${M00_REPO}/tasks/auto_aim/classifier.cpp"
  "${M00_REPO}/tasks/auto_aim/aimer.cpp"
  "${M00_REPO}/tasks/auto_aim/shooter.cpp"

  "${M00_REPO}/tasks/auto_aim/target_transactions.cpp"
  "${M00_REPO}/tasks/auto_aim/observation/association.cpp"
  "${M00_REPO}/tasks/auto_aim/observation/initialization.cpp"
  "${M00_REPO}/tasks/auto_aim/core/time_alignment.cpp"
  "${M00_REPO}/tasks/auto_aim/roi/predictor.cpp"
  "${M00_REPO}/tasks/auto_aim/data/session.cpp"
  "${M00_REPO}/tasks/auto_aim/roi/debug.cpp"
  "${M00_REPO}/tools/trajectory.cpp"
  # --- 工具库：数学/滤波/日志（无硬件依赖） ---
  "${M00_REPO}/tools/math_tools.cpp"
  "${M00_REPO}/tools/logger.cpp"
  "${M00_REPO}/tools/extended_kalman_filter.cpp")

# 明确排除并记录原因的源（不得静默遗漏）：
#   io/cboard.cpp      -> <linux/can.h>（SocketCAN，仅 Linux 目标机）
#   tasks/auto_aim/detector.cpp、yolos/*.cpp -> 既有 fmt10 枚举格式化缺陷 + OpenVINO
#   其余 io/*.cpp      -> 厂商 SDK / V4L2 / ROS2
set(M00_OFFLINE_CORE_EXCLUDED
  "io/cboard.cpp" "io/camera.cpp" "io/hikrobot/hikrobot.cpp"
  "io/mindvision/mindvision.cpp" "io/usbcamera/usbcamera.cpp"
  "io/dm_imu/dm_imu.cpp" "io/gimbal/gimbal.cpp" "io/ros2/*"
  "tasks/auto_aim/detector.cpp" "tasks/auto_aim/yolos/*.cpp")

# ---------------------------------------------------------------------------
# 目标定义
# ---------------------------------------------------------------------------
function(m00_add_offline_core target)
  add_library(${target} STATIC ${M00_OFFLINE_CORE_SOURCES})
  target_include_directories(${target} PUBLIC
    "${M00_REPO}"
    "${EIGEN3_INCLUDE_DIR}"
    "${OpenCV_INCLUDE_DIRS}")
  # 与仓库既有风格一致使用 C++17；不开 -Werror，因为原代码含既有告警，
  # 强开会把"接入核心"变成"重写既有代码"。
  target_compile_features(${target} PUBLIC cxx_std_17)
  # 必须用带命名空间的 IMPORTED 目标链接 yaml-cpp：裸名 `yaml-cpp` 只产生
  # -lyaml-cpp，既不传 include 路径也不传库目录，链接期会直接失败。
  if(TARGET yaml-cpp::yaml-cpp)
    set(M00_YAML_TARGET yaml-cpp::yaml-cpp)
  else()
    set(M00_YAML_TARGET yaml-cpp)
  endif()
  target_link_libraries(${target} PUBLIC
    Eigen3::Eigen ${OpenCV_LIBS} ${M00_YAML_TARGET} fmt::fmt spdlog::spdlog)
  if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    target_compile_options(${target} PRIVATE -Wall -Wextra)
  endif()
endfunction()
