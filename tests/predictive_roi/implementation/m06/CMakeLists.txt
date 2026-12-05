cmake_minimum_required(VERSION 3.16)
project(predictive_roi_m06_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

enable_testing()

find_package(Eigen3 3.4 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core calib3d imgcodecs imgproc)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)

set(M06_REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../..")
get_filename_component(M06_REPOSITORY_ROOT "${M06_REPOSITORY_ROOT}" ABSOLUTE)

# ROI 层 + 观测/核心层（不含 YOLO/OpenVINO 与 FrameProcessor，单独一组）。
set(M06_ROI_SOURCES
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/roi/snapshot.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/roi/predictor.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/roi/scheduler.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/core/geometry.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/core/estimate.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/core/transaction.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/core/time_alignment.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/observation/association.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/observation/quality.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/observation/initialization.cpp
  ${M06_REPOSITORY_ROOT}/tools/math_tools.cpp
  ${M06_REPOSITORY_ROOT}/tools/extended_kalman_filter.cpp
  ${M06_REPOSITORY_ROOT}/tools/logger.cpp
)

# 投影相关测试需要真实的 Solver/几何解析。
set(M06_SOLVER_SOURCES
  ${M06_ROI_SOURCES}
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/solver.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/observation/geometry_resolver.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/armor.cpp
)

set(M06_CONTROL_SOURCES
  ${M06_SOLVER_SOURCES}
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/runtime/control.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/aimer.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/target.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/target_transactions.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/shooter.cpp
  ${M06_REPOSITORY_ROOT}/tools/trajectory.cpp
)

# 端到端观测链需要 Tracker + Target + 事务账本。
set(M06_TRACKER_SOURCES
  ${M06_SOLVER_SOURCES}
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/tracker.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/target.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/target_transactions.cpp
)

# Aimer 的旋转档位测试需要 Target 与弹道。
set(M06_AIMER_SOURCES
  ${M06_SOLVER_SOURCES}
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/aimer.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/target.cpp
  ${M06_REPOSITORY_ROOT}/tasks/auto_aim/target_transactions.cpp
  ${M06_REPOSITORY_ROOT}/tools/trajectory.cpp
)

function(m06_add_test name)
  add_executable(${name} ${name}.cpp ${ARGN})
  target_include_directories(${name} PRIVATE
    ${M06_REPOSITORY_ROOT}
    ${M06_REPOSITORY_ROOT}/.deps/env/include
  )
  target_link_libraries(${name} PRIVATE
    Eigen3::Eigen
    opencv_core opencv_calib3d opencv_imgcodecs opencv_imgproc
    fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp
  )
  target_compile_definitions(${name} PRIVATE
    M06_REPOSITORY_ROOT="${M06_REPOSITORY_ROOT}")
  target_compile_options(${name} PRIVATE -Wall -Wextra)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

m06_add_test(m06_snapshot_query ${M06_SOLVER_SOURCES})
m06_add_test(m06_rotation_regime ${M06_AIMER_SOURCES})
m06_add_test(m06_aimer_rotation_policy ${M06_AIMER_SOURCES})
m06_add_test(m06_roi_bounds ${M06_SOLVER_SOURCES})
m06_add_test(m06_scheduler_plan ${M06_SOLVER_SOURCES})
m06_add_test(m06_control_age ${M06_CONTROL_SOURCES})
m06_add_test(m06_gimbal_rotation ${M06_SOLVER_SOURCES})
m06_add_test(m06_aimer_copy ${M06_AIMER_SOURCES})
m06_add_test(m06_frame_loop ${M06_TRACKER_SOURCES})
m06_add_test(m06_display_content ${M06_SOLVER_SOURCES})
