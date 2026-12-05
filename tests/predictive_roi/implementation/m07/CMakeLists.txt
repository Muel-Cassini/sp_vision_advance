cmake_minimum_required(VERSION 3.16)
project(predictive_roi_m07_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

enable_testing()

find_package(Eigen3 3.4 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)

set(M07_REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../..")
get_filename_component(M07_REPOSITORY_ROOT "${M07_REPOSITORY_ROOT}" ABSOLUTE)

# 三个 M07 实现文件 + 它们依赖的 core/observation 基础。
set(M07_SOURCES
  ${M07_REPOSITORY_ROOT}/tasks/auto_aim/roi/debug.cpp
  ${M07_REPOSITORY_ROOT}/tasks/auto_aim/data/session.cpp
  ${M07_REPOSITORY_ROOT}/tasks/auto_aim/evaluation/replay.cpp
  ${M07_REPOSITORY_ROOT}/tasks/auto_aim/core/geometry.cpp
  ${M07_REPOSITORY_ROOT}/tasks/auto_aim/core/estimate.cpp
  ${M07_REPOSITORY_ROOT}/tasks/auto_aim/core/transaction.cpp
  ${M07_REPOSITORY_ROOT}/tasks/auto_aim/observation/association.cpp
  ${M07_REPOSITORY_ROOT}/tasks/auto_aim/observation/initialization.cpp
  ${M07_REPOSITORY_ROOT}/tasks/auto_aim/observation/quality.cpp
  ${M07_REPOSITORY_ROOT}/tasks/auto_aim/armor.cpp
  ${M07_REPOSITORY_ROOT}/tools/math_tools.cpp
  ${M07_REPOSITORY_ROOT}/tools/extended_kalman_filter.cpp
  ${M07_REPOSITORY_ROOT}/tools/logger.cpp
)

function(m07_add_test name)
  add_executable(${name} ${name}.cpp ${M07_SOURCES})
  target_include_directories(${name} PRIVATE
    ${M07_REPOSITORY_ROOT}
    ${M07_REPOSITORY_ROOT}/.deps/env/include
  )
  target_link_libraries(${name} PRIVATE
    Eigen3::Eigen
    opencv_core opencv_imgcodecs opencv_imgproc
    fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp
  )
  target_compile_options(${name} PRIVATE -Wall -Wextra)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

m07_add_test(m07_debug_record)
m07_add_test(m07_sample_budget)
m07_add_test(m07_session_split)
m07_add_test(m07_replay_scope)
