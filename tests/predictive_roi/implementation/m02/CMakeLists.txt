cmake_minimum_required(VERSION 3.16)
project(predictive_roi_implementation_m02 LANGUAGES CXX)

# M02：时间映射、最新帧与非消费式 IMU 历史的真实测试入口。
#
# 只编译 M02 自有实现。io/cboard.cpp 依赖 <linux/can.h>（SocketCAN），
# macOS 上不可编译，因此**不纳入**本机测试目标；
# CBoard::imu_at_with_metadata 的 Linux 验证状态在 HANDOFF 中单独报告。

enable_testing()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

get_filename_component(ROI_REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
message(STATUS "M02 repository root: ${ROI_REPOSITORY_ROOT}")

find_package(Eigen3 QUIET)
find_package(OpenCV QUIET)
find_package(fmt QUIET)
find_package(spdlog QUIET)

set(M02_DEPS_OK FALSE)
if(Eigen3_FOUND AND OpenCV_FOUND AND fmt_FOUND AND spdlog_FOUND)
  set(M02_DEPS_OK TRUE)
else()
  message(WARNING
    "M02 tests NOT built: missing deps (Eigen3=${Eigen3_FOUND} OpenCV=${OpenCV_FOUND} "
    "fmt=${fmt_FOUND} spdlog=${spdlog_FOUND}). 报告为未启用，不以替身通过。")
endif()

if(M02_DEPS_OK)
  set(M02_SOURCES
    "${ROI_REPOSITORY_ROOT}/tasks/auto_aim/core/time_alignment.cpp"
    "${ROI_REPOSITORY_ROOT}/io/pose_history.cpp"
    "${ROI_REPOSITORY_ROOT}/io/frame_delivery.cpp")

  function(m02_add_test name)
    add_executable(${name} ${name}.cpp ${M02_SOURCES})
    target_include_directories(${name} PRIVATE
      "${ROI_REPOSITORY_ROOT}" "${EIGEN3_INCLUDE_DIR}" ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(${name} PRIVATE
      ${OpenCV_LIBS} fmt::fmt spdlog::spdlog)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
      target_compile_options(${name} PRIVATE -Wall -Wextra)
    endif()
    target_compile_definitions(${name} PRIVATE
      M02_REPOSITORY_ROOT="${ROI_REPOSITORY_ROOT}")
    # 线程测试需要 pthread
    find_package(Threads REQUIRED)
    target_link_libraries(${name} PRIVATE Threads::Threads)
    add_test(NAME ${name} COMMAND ${name})
    set_tests_properties(${name} PROPERTIES LABELS "m02;p1_core")
  endfunction()

  # g1_latest_frame_delivery
  m02_add_test(m02_frame_delivery)
  # g1_imu_history_bounded_query
  m02_add_test(m02_pose_history)
  # g1_time_mapping_signs
  m02_add_test(m02_time_mapping)
  # g1_eligibility_epoch_and_age
  m02_add_test(m02_eligibility)
endif()
