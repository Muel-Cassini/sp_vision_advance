cmake_minimum_required(VERSION 3.16)
project(predictive_roi_implementation_m01 LANGUAGES CXX)

# M01：纯运动、模型快照与 Target 原子事务的真实测试入口。
#
# 只编译 M01 自有实现 + 它们真实依赖的既有算法源；
# 不链接 target_transactions.cpp（它依赖 M05 的 apply_accepted_observations，
# 该符号尚无定义），因此不引入任何测试替身或桩实现。

enable_testing()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

get_filename_component(ROI_REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
message(STATUS "M01 repository root: ${ROI_REPOSITORY_ROOT}")

find_package(Eigen3 QUIET)
find_package(OpenCV QUIET)
find_package(fmt QUIET)
find_package(spdlog QUIET)
find_package(yaml-cpp QUIET)

set(M01_DEPS_OK FALSE)
if(Eigen3_FOUND AND OpenCV_FOUND AND fmt_FOUND AND spdlog_FOUND AND yaml-cpp_FOUND)
  set(M01_DEPS_OK TRUE)
else()
  message(WARNING
    "M01 tests NOT built: missing deps (Eigen3=${Eigen3_FOUND} OpenCV=${OpenCV_FOUND} "
    "fmt=${fmt_FOUND} spdlog=${spdlog_FOUND} yaml-cpp=${yaml-cpp_FOUND}). "
    "报告为未启用，不以替身通过。")
endif()

if(M01_DEPS_OK)
  # 真实实现与它们真实依赖的既有源。
  set(M01_SOURCES
    "${ROI_REPOSITORY_ROOT}/tasks/auto_aim/core/estimate.cpp"
    "${ROI_REPOSITORY_ROOT}/tasks/auto_aim/core/transaction.cpp"
    "${ROI_REPOSITORY_ROOT}/tasks/auto_aim/target.cpp"
    "${ROI_REPOSITORY_ROOT}/tasks/auto_aim/observation/quality.cpp"
    "${ROI_REPOSITORY_ROOT}/tasks/auto_aim/armor.cpp"
    "${ROI_REPOSITORY_ROOT}/tools/math_tools.cpp"
    "${ROI_REPOSITORY_ROOT}/tools/logger.cpp"
    "${ROI_REPOSITORY_ROOT}/tools/extended_kalman_filter.cpp")

  function(m01_add_test name)
    add_executable(${name} ${name}.cpp ${M01_SOURCES})
    target_include_directories(${name} PRIVATE
      "${ROI_REPOSITORY_ROOT}" "${EIGEN3_INCLUDE_DIR}" ${OpenCV_INCLUDE_DIRS})
    if(TARGET yaml-cpp::yaml-cpp)
      target_link_libraries(${name} PRIVATE
        ${OpenCV_LIBS} yaml-cpp::yaml-cpp fmt::fmt spdlog::spdlog)
    else()
      target_link_libraries(${name} PRIVATE
        ${OpenCV_LIBS} yaml-cpp fmt::fmt spdlog::spdlog)
    endif()
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
      target_compile_options(${name} PRIVATE -Wall -Wextra)
    endif()
    target_compile_definitions(${name} PRIVATE
      M01_REPOSITORY_ROOT="${ROI_REPOSITORY_ROOT}")
    add_test(NAME ${name} COMMAND ${name})
    set_tests_properties(${name} PROPERTIES LABELS "m01;p1_core")
  endfunction()

  # 纯原语与既有 Target::predict 的数值等价（主责 g0_shared_propagation_equivalence）
  m01_add_test(m01_propagation)
  # 2/3/4 块模型枚举与边界（主责 g0_model_candidate_bounds）
  m01_add_test(m01_model_enumeration)
  # 快照只读性与初始化导出门控（主责 g0_initialization_snapshot_value）
  m01_add_test(m01_snapshot)
  # 事务校验：重复/过期/错代次/错资产（主责 g2_duplicate_commit_rejected,
  # g2_stale_transaction_rejected, g2_atomic_commit_single_prediction）
  m01_add_test(m01_transaction)
endif()
