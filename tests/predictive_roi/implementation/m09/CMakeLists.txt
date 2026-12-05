cmake_minimum_required(VERSION 3.16)
project(predictive_roi_m09_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

enable_testing()

find_package(Eigen3 3.4 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core calib3d imgproc)
find_package(OpenVINO REQUIRED COMPONENTS Runtime)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)

set(M09_REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../..")
get_filename_component(M09_REPOSITORY_ROOT "${M09_REPOSITORY_ROOT}" ABSOLUTE)

# M09 的三个实现文件 + 真实的变换/求解/核心依赖（不使用生产桩）。
set(M09_SOURCES
  ${M09_REPOSITORY_ROOT}/tasks/auto_aim/roi/resolution.cpp
  ${M09_REPOSITORY_ROOT}/tasks/auto_aim/roi/async_binding.cpp
  ${M09_REPOSITORY_ROOT}/tasks/auto_aim/observation/localizer.cpp
  ${M09_REPOSITORY_ROOT}/tasks/auto_aim/roi/transform.cpp
  ${M09_REPOSITORY_ROOT}/tasks/auto_aim/solver.cpp
  ${M09_REPOSITORY_ROOT}/tasks/auto_aim/observation/geometry_resolver.cpp
  ${M09_REPOSITORY_ROOT}/tasks/auto_aim/core/geometry.cpp
  ${M09_REPOSITORY_ROOT}/tasks/auto_aim/core/estimate.cpp
  ${M09_REPOSITORY_ROOT}/tasks/auto_aim/armor.cpp
  ${M09_REPOSITORY_ROOT}/tools/math_tools.cpp
  ${M09_REPOSITORY_ROOT}/tools/logger.cpp
)

function(m09_add_test name)
  add_executable(${name} ${name}.cpp ${M09_SOURCES})
  target_include_directories(${name} PRIVATE
    ${M09_REPOSITORY_ROOT}
    ${M09_REPOSITORY_ROOT}/.deps/env/include
    ${M09_REPOSITORY_ROOT}/.deps/env/include/eigen3
    ${M09_REPOSITORY_ROOT}/.deps/env/include/opencv4
  )
  target_link_libraries(${name} PRIVATE
    Eigen3::Eigen
    opencv_core opencv_calib3d opencv_imgproc
    openvino::runtime
    fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp
  )
  target_compile_definitions(${name} PRIVATE
    M09_REPOSITORY_ROOT="${M09_REPOSITORY_ROOT}")
  target_compile_options(${name} PRIVATE -Wall -Wextra)
  add_test(NAME ${name} COMMAND ${name})
  set_tests_properties(${name} PROPERTIES LABELS "m09;p4_conditional")
endfunction()

# g4_resolution_missing_assets_disabled / g4_resolution_tensor_decoder_shapes
m09_add_test(m09_resolution_tensor_decoder)

# g4_resolution_joint_pixels_hysteresis
m09_add_test(m09_resolution_joint_pixels)

# g4_async_frame_asset_binding
m09_add_test(m09_async_frame_asset_binding)

# g4_localizer_asset_and_budget_gate
m09_add_test(m09_localizer_asset_and_budget_gate)
