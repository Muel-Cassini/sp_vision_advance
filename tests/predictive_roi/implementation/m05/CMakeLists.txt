cmake_minimum_required(VERSION 3.16)
project(predictive_roi_m05_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

enable_testing()

find_package(Eigen3 3.4 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core calib3d imgproc)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)

set(M05_REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../..")

# 观测链：纯算法部分（不依赖 Solver/YAML）
set(M05_OBSERVATION_SOURCES
  ${M05_REPOSITORY_ROOT}/tasks/auto_aim/observation/association.cpp
  ${M05_REPOSITORY_ROOT}/tasks/auto_aim/observation/initialization.cpp
  ${M05_REPOSITORY_ROOT}/tasks/auto_aim/observation/quality.cpp
  ${M05_REPOSITORY_ROOT}/tasks/auto_aim/core/geometry.cpp
  ${M05_REPOSITORY_ROOT}/tasks/auto_aim/core/estimate.cpp
  ${M05_REPOSITORY_ROOT}/tasks/auto_aim/core/transaction.cpp
  ${M05_REPOSITORY_ROOT}/tools/math_tools.cpp
  ${M05_REPOSITORY_ROOT}/tools/extended_kalman_filter.cpp
  ${M05_REPOSITORY_ROOT}/tools/logger.cpp
)

function(m05_add_test name)
  add_executable(${name} ${name}.cpp ${ARGN} ${M05_OBSERVATION_SOURCES})
  target_include_directories(${name} PRIVATE
    ${M05_REPOSITORY_ROOT}
    ${M05_REPOSITORY_ROOT}/.deps/env/include
    ${CMAKE_SOURCE_DIR}
  )
  target_link_libraries(${name} PRIVATE
    Eigen3::Eigen
    opencv_core opencv_calib3d opencv_imgproc
    fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp
  )
  target_compile_options(${name} PRIVATE -Wall -Wextra)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

m05_add_test(m05_initialization_provenance)
m05_add_test(m05_association_one_to_one)
m05_add_test(m05_innovation_gating)

# Tracker::track_frame 与 Target 提交联动需要完整链接（Solver/YAML/OpenCV）。
if(yaml-cpp_FOUND AND fmt_FOUND AND spdlog_FOUND)
  set(M05_SOLVER_SOURCES
    ${M05_REPOSITORY_ROOT}/tasks/auto_aim/solver.cpp
    ${M05_REPOSITORY_ROOT}/tasks/auto_aim/tracker.cpp
    ${M05_REPOSITORY_ROOT}/tasks/auto_aim/target.cpp
    ${M05_REPOSITORY_ROOT}/tasks/auto_aim/target_transactions.cpp
    ${M05_REPOSITORY_ROOT}/tasks/auto_aim/armor.cpp
    ${M05_REPOSITORY_ROOT}/tasks/auto_aim/observation/geometry_resolver.cpp
  )

  function(m05_add_tracker_test name)
    add_executable(${name} ${name}.cpp ${M05_SOLVER_SOURCES} ${M05_OBSERVATION_SOURCES})
    target_include_directories(${name} PRIVATE
      ${M05_REPOSITORY_ROOT}
      ${M05_REPOSITORY_ROOT}/.deps/env/include
      ${CMAKE_SOURCE_DIR}
    )
    target_link_libraries(${name} PRIVATE
      Eigen3::Eigen
      opencv_core opencv_calib3d opencv_imgproc
      fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp
    )
    target_compile_definitions(${name} PRIVATE
      M05_REPOSITORY_ROOT="${M05_REPOSITORY_ROOT}")
    target_compile_options(${name} PRIVATE -Wall -Wextra)
    add_test(NAME ${name} COMMAND ${name})
  endfunction()

  m05_add_tracker_test(m05_track_frame_transaction)
  m05_add_tracker_test(m05_rejection_no_refresh)
endif()
