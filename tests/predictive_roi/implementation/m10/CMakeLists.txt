cmake_minimum_required(VERSION 3.16)
project(predictive_roi_m10_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

enable_testing()

find_package(Eigen3 3.4 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core calib3d imgproc)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)

set(M10_REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../..")
get_filename_component(M10_REPOSITORY_ROOT "${M10_REPOSITORY_ROOT}" ABSOLUTE)

set(M10_SOURCES
  ${M10_REPOSITORY_ROOT}/tasks/auto_aim/observation/quality.cpp
  ${M10_REPOSITORY_ROOT}/tasks/auto_aim/observation/association.cpp
  ${M10_REPOSITORY_ROOT}/tasks/auto_aim/observation/geometry_resolver.cpp
  ${M10_REPOSITORY_ROOT}/tasks/auto_aim/solver.cpp
  ${M10_REPOSITORY_ROOT}/tasks/auto_aim/core/geometry.cpp
  ${M10_REPOSITORY_ROOT}/tasks/auto_aim/core/estimate.cpp
  ${M10_REPOSITORY_ROOT}/tasks/auto_aim/core/transaction.cpp
  ${M10_REPOSITORY_ROOT}/tasks/auto_aim/armor.cpp
  ${M10_REPOSITORY_ROOT}/tools/math_tools.cpp
  ${M10_REPOSITORY_ROOT}/tools/extended_kalman_filter.cpp
  ${M10_REPOSITORY_ROOT}/tools/logger.cpp
)

function(m10_add_test name)
  add_executable(${name} ${name}.cpp ${M10_SOURCES})
  target_include_directories(${name} PRIVATE
    ${M10_REPOSITORY_ROOT}
    ${M10_REPOSITORY_ROOT}/.deps/env/include
    ${M10_REPOSITORY_ROOT}/.deps/env/include/eigen3
    ${M10_REPOSITORY_ROOT}/.deps/env/include/opencv4
  )
  target_link_libraries(${name} PRIVATE
    Eigen3::Eigen
    opencv_core opencv_calib3d opencv_imgproc
    fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp
  )
  target_compile_definitions(${name} PRIVATE
    M10_REPOSITORY_ROOT="${M10_REPOSITORY_ROOT}")
  target_compile_options(${name} PRIVATE -Wall -Wextra)
  add_test(NAME ${name} COMMAND ${name})
  set_tests_properties(${name} PROPERTIES LABELS "m10;p1_quality;p4_conditional")
endfunction()

# g4_noise_legacy_and_calibration_gate
m10_add_test(m10_quality_legacy_noise)
