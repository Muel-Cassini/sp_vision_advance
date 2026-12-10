cmake_minimum_required(VERSION 3.16)
project(predictive_roi_integration_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 3.4 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(OpenVINO REQUIRED COMPONENTS Runtime)

set(INTEGRATION_REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../..")
get_filename_component(INTEGRATION_REPOSITORY_ROOT "${INTEGRATION_REPOSITORY_ROOT}" ABSOLUTE)

# 真实编排代码：pipeline（扩张 + 选档 + 计划）及其 ROI/观测/核心依赖。
set(INTEGRATION_SOURCES
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/runtime/frame_processor.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/runtime/configuration.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/roi/debug.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/observation/localizer.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/evaluation/replay.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/evaluation/replay_runtime.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/io/frame_delivery.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/data/session.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/omniperception/decider_core.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/roi/pipeline.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/roi/config.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/roi/scheduler.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/roi/predictor.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/roi/snapshot.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/roi/transform.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/roi/network.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/roi/uncertainty.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/roi/resolution.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/solver.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/tracker.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/target.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/shooter.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/aimer.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/runtime/control.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tools/trajectory.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/target_transactions.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/armor.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/classifier.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/detector.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/voter.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/yolo.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/yolos/yolov5.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/yolos/yolov8.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/yolos/yolo11.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/observation/association.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/observation/quality.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/observation/geometry_resolver.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/observation/initialization.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/core/geometry.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/core/estimate.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/core/transaction.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/core/time_alignment.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tools/math_tools.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tools/img_tools.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tools/extended_kalman_filter.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tools/logger.cpp)

# 直接复用 M08 的合成夹具头（明确 synthetic_test_asset）。
add_executable(g4_runtime_pipeline_integration
  g4_runtime_pipeline_integration.cpp ${INTEGRATION_SOURCES})
target_include_directories(g4_runtime_pipeline_integration PRIVATE
  ${INTEGRATION_REPOSITORY_ROOT}
  ${INTEGRATION_REPOSITORY_ROOT}/.deps/env/include
  ${INTEGRATION_REPOSITORY_ROOT}/.deps/env/include/eigen3
  ${INTEGRATION_REPOSITORY_ROOT}/.deps/env/include/opencv4
  ${CMAKE_CURRENT_SOURCE_DIR}/../m08
)
target_link_libraries(g4_runtime_pipeline_integration PRIVATE
  Eigen3::Eigen
  ${OpenCV_LIBS}
  fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp openvino::runtime)
target_compile_definitions(g4_runtime_pipeline_integration PRIVATE
  M08_REPOSITORY_ROOT="${INTEGRATION_REPOSITORY_ROOT}")
# 集成测试现在会执行真实 OpenVINO 640 推理；不允许用 dynamic_lookup
# 掩盖缺失符号（那会在运行时跳到空地址）。缺符号必须链接期失败。
target_compile_options(g4_runtime_pipeline_integration PRIVATE -Wall -Wextra)
add_test(NAME g4_runtime_pipeline_integration COMMAND g4_runtime_pipeline_integration)
set_tests_properties(g4_runtime_pipeline_integration PROPERTIES LABELS "integration;p4_conditional")

# g1_skipped_frame_feedback：只依赖真实 finalize_frame_feedback /
# make_skipped_frame_result；不构造相机/CAN/ROS2 对象。链接完整运行时源，
# 避免用空实现替换 FrameProcessor 的真实依赖。
add_executable(m06_skipped_feedback
  ../m06/m06_skipped_feedback.cpp
  ${INTEGRATION_SOURCES}
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/runtime/frame_processor.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/runtime/configuration.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/roi/debug.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/roi/async_binding.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/observation/localizer.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/data/session.cpp)
target_include_directories(m06_skipped_feedback PRIVATE
  ${INTEGRATION_REPOSITORY_ROOT}
  ${INTEGRATION_REPOSITORY_ROOT}/.deps/env/include
  ${INTEGRATION_REPOSITORY_ROOT}/.deps/env/include/eigen3
  ${INTEGRATION_REPOSITORY_ROOT}/.deps/env/include/opencv4)
target_link_libraries(m06_skipped_feedback PRIVATE
  Eigen3::Eigen
  ${OpenCV_LIBS}
  fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp openvino::runtime)
target_compile_options(m06_skipped_feedback PRIVATE -Wall -Wextra)
add_test(NAME m06_skipped_feedback COMMAND m06_skipped_feedback)
set_tests_properties(m06_skipped_feedback PROPERTIES LABELS "integration;g1")

# 真实链接检查：四个公共校验源文件放在同一个可执行目标里。若
# roi::validate_pipeline_config 或 runtime::validate_runtime_config 仍有
# 重复定义，链接阶段会失败；不再只检查 .o 是否生成。
# 该目标只做符号/链接诊断，运行时不触碰相机、CAN 或 ROS2。
add_executable(validator_link_check validator_link_check.cpp
  ${INTEGRATION_SOURCES}
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/runtime/frame_processor.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/runtime/configuration.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/roi/debug.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/observation/localizer.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/data/session.cpp)
target_include_directories(validator_link_check PRIVATE ${INTEGRATION_REPOSITORY_ROOT} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(validator_link_check PRIVATE Eigen3::Eigen ${OpenCV_LIBS}
  fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp openvino::runtime)
add_test(NAME validator_link_check COMMAND validator_link_check)
set_tests_properties(validator_link_check PROPERTIES LABELS "integration;link;p0_bootstrap")

# Permanent Dec04 negative-path and nonempty detection acceptance.
add_executable(dec04_regressions dec04_regressions.cpp ${INTEGRATION_SOURCES})
target_include_directories(dec04_regressions PRIVATE ${INTEGRATION_REPOSITORY_ROOT} ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(dec04_regressions PRIVATE M05_REPOSITORY_ROOT="${INTEGRATION_REPOSITORY_ROOT}")
target_link_libraries(dec04_regressions PRIVATE Eigen3::Eigen ${OpenCV_LIBS}
  fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp openvino::runtime)
foreach(case armor timing shoot_mode ros_position decoder_ids postprocess_contract sample_budget
             switched_target prediction_control capture_adapter nonempty_commit sample_clip replay_runtime runtime_logging control_binding)
  add_test(NAME dec04_${case} COMMAND dec04_regressions ${case})
  set_tests_properties(dec04_${case} PROPERTIES WORKING_DIRECTORY "${INTEGRATION_REPOSITORY_ROOT}" LABELS "regression;production_path")
endforeach()

# Read the PRODUCTION auto_aim source list, not a hand-written Decider addition.
# Platform I/O/multithread/planner targets require the Linux toolchain; all other
# auto_aim objects must link in an ordinary non-sentry consumer on this host.
file(STRINGS "${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/CMakeLists.txt" production_lines ENCODING UTF-8)
set(production_sources)
foreach(line IN LISTS production_lines)
  string(STRIP "${line}" source)
  if(source MATCHES "^[A-Za-z0-9_./]+[.]cpp$")
    if(NOT source MATCHES "^(multithread/|planner/)")
      list(APPEND production_sources "${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/${source}")
    endif()
  endif()
endforeach()
if(NOT production_sources)
  message(FATAL_ERROR "No production auto_aim sources parsed")
endif()
add_executable(root_non_sentry_dependency_check root_non_sentry_dependency_check.cpp
  ${production_sources}
  ${INTEGRATION_REPOSITORY_ROOT}/io/frame_delivery.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tools/extended_kalman_filter.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tools/logger.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tools/math_tools.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tools/trajectory.cpp
  ${INTEGRATION_REPOSITORY_ROOT}/tools/img_tools.cpp)
target_include_directories(root_non_sentry_dependency_check PRIVATE ${INTEGRATION_REPOSITORY_ROOT} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(root_non_sentry_dependency_check PRIVATE Eigen3::Eigen ${OpenCV_LIBS}
  fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp openvino::runtime)
add_test(NAME root_non_sentry_dependency_check COMMAND root_non_sentry_dependency_check)

# Round 2: YAML-loaded nonempty initialization, motion convention, stale ROI,
# calibration rebinding and class mapping identity; all real production sources.
add_executable(round2_regressions round2_regressions.cpp ${INTEGRATION_SOURCES})
target_include_directories(round2_regressions PRIVATE ${INTEGRATION_REPOSITORY_ROOT} ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(round2_regressions PRIVATE M05_REPOSITORY_ROOT="${INTEGRATION_REPOSITORY_ROOT}")
target_link_libraries(round2_regressions PRIVATE Eigen3::Eigen ${OpenCV_LIBS}
  fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp openvino::runtime)
add_test(NAME round2_regressions COMMAND round2_regressions)
set_tests_properties(round2_regressions PROPERTIES WORKING_DIRECTORY "${INTEGRATION_REPOSITORY_ROOT}"
  LABELS "regression;production_path;yaml")

# Compile the ACTUAL entry translation unit, without linking platform drivers.
# Public CBoard/ROS2 interfaces do not require their Linux/ROS implementation headers.
add_library(sentry_entry_compile OBJECT ${INTEGRATION_REPOSITORY_ROOT}/src/sentry.cpp)
target_include_directories(sentry_entry_compile PRIVATE ${INTEGRATION_REPOSITORY_ROOT} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(sentry_entry_compile PRIVATE Eigen3::Eigen ${OpenCV_LIBS}
  fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp)
add_test(NAME sentry_entry_compile COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR} --target sentry_entry_compile)
set_tests_properties(sentry_entry_compile PROPERTIES LABELS "compile;production_entry")

# Compile the U-path async detector translation unit; no camera/model is loaded.
add_library(async_detector_compile OBJECT
  ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/multithread/async_detector.cpp)
target_include_directories(async_detector_compile PRIVATE ${INTEGRATION_REPOSITORY_ROOT} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(async_detector_compile PRIVATE Eigen3::Eigen ${OpenCV_LIBS}
  fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp openvino::runtime)
add_test(NAME async_detector_compile COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR} --target async_detector_compile)
set_tests_properties(async_detector_compile PROPERTIES LABELS "compile;production_entry")

add_executable(round3_regressions round3_regressions.cpp ${INTEGRATION_SOURCES})
target_include_directories(round3_regressions PRIVATE ${INTEGRATION_REPOSITORY_ROOT} ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(round3_regressions PRIVATE M05_REPOSITORY_ROOT="${INTEGRATION_REPOSITORY_ROOT}")
target_link_libraries(round3_regressions PRIVATE Eigen3::Eigen ${OpenCV_LIBS} fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp openvino::runtime)
add_test(NAME round3_regressions COMMAND round3_regressions)
set_tests_properties(round3_regressions PROPERTIES WORKING_DIRECTORY "${INTEGRATION_REPOSITORY_ROOT}" LABELS "regression;production_path")

add_executable(round4_regressions round4_regressions.cpp ${INTEGRATION_SOURCES})
target_include_directories(round4_regressions PRIVATE ${INTEGRATION_REPOSITORY_ROOT} ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(round4_regressions PRIVATE M05_REPOSITORY_ROOT="${INTEGRATION_REPOSITORY_ROOT}")
target_link_libraries(round4_regressions PRIVATE Eigen3::Eigen ${OpenCV_LIBS} fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp openvino::runtime)
add_test(NAME round4_regressions COMMAND round4_regressions)
set_tests_properties(round4_regressions PROPERTIES WORKING_DIRECTORY "${INTEGRATION_REPOSITORY_ROOT}" LABELS "regression;production_path")

foreach(case round5_regressions round5_async_regressions)
  add_executable(${case} ${case}.cpp ${INTEGRATION_SOURCES}
    ${INTEGRATION_REPOSITORY_ROOT}/io/pose_history.cpp
    ${INTEGRATION_REPOSITORY_ROOT}/tasks/auto_aim/roi/async_binding.cpp)
  target_include_directories(${case} PRIVATE ${INTEGRATION_REPOSITORY_ROOT} ${OpenCV_INCLUDE_DIRS})
  target_compile_definitions(${case} PRIVATE M05_REPOSITORY_ROOT="${INTEGRATION_REPOSITORY_ROOT}")
  target_link_libraries(${case} PRIVATE Eigen3::Eigen ${OpenCV_LIBS} fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp openvino::runtime)
  add_test(NAME ${case} COMMAND ${case})
  set_tests_properties(${case} PROPERTIES WORKING_DIRECTORY "${INTEGRATION_REPOSITORY_ROOT}" LABELS "regression;production_path")
endforeach()

add_executable(round6_regressions round6_regressions.cpp ${INTEGRATION_SOURCES})
target_include_directories(round6_regressions PRIVATE ${INTEGRATION_REPOSITORY_ROOT} ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(round6_regressions PRIVATE M05_REPOSITORY_ROOT="${INTEGRATION_REPOSITORY_ROOT}")
target_link_libraries(round6_regressions PRIVATE Eigen3::Eigen ${OpenCV_LIBS} fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp openvino::runtime)
add_test(NAME round6_regressions COMMAND round6_regressions)
set_tests_properties(round6_regressions PROPERTIES WORKING_DIRECTORY "${INTEGRATION_REPOSITORY_ROOT}" LABELS "regression;production_path")

add_executable(round7_regressions round7_regressions.cpp ${INTEGRATION_SOURCES})
target_include_directories(round7_regressions PRIVATE ${INTEGRATION_REPOSITORY_ROOT} ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(round7_regressions PRIVATE M05_REPOSITORY_ROOT="${INTEGRATION_REPOSITORY_ROOT}")
target_link_libraries(round7_regressions PRIVATE Eigen3::Eigen ${OpenCV_LIBS} fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp openvino::runtime)
add_test(NAME round7_regressions COMMAND round7_regressions)
set_tests_properties(round7_regressions PROPERTIES WORKING_DIRECTORY "${INTEGRATION_REPOSITORY_ROOT}" LABELS "regression;production_path")
