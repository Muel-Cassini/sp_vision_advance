cmake_minimum_required(VERSION 3.16)
project(predictive_roi_m04 LANGUAGES CXX)

enable_testing()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 QUIET)
find_package(OpenCV QUIET)
find_package(fmt QUIET)
find_package(spdlog QUIET)
find_package(yaml-cpp QUIET)

if(NOT Eigen3_FOUND OR NOT OpenCV_FOUND)
  message(WARNING
    "M04 tests need real Eigen3 and OpenCV; nothing will be built. "
    "Do not substitute fake headers to make this configuration appear to succeed.")
  return()
endif()

set(M04_REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../..")
get_filename_component(M04_REPOSITORY_ROOT "${M04_REPOSITORY_ROOT}" ABSOLUTE)

# geometry.cpp / geometry_resolver.cpp 不依赖 OpenVINO，可离线全部测试。
# solver.cpp 依赖 yaml-cpp/fmt/spdlog 与真实标定文件，单独成目标。
set(M04_OFFLINE_SOURCES
  "${M04_REPOSITORY_ROOT}/tasks/auto_aim/core/geometry.cpp"
  "${M04_REPOSITORY_ROOT}/tasks/auto_aim/observation/geometry_resolver.cpp"
)

find_package(Threads REQUIRED)

function(m04_add_test name)
  add_executable(${name} ${name}.cpp ${M04_OFFLINE_SOURCES})
  target_include_directories(${name} PRIVATE "${M04_REPOSITORY_ROOT}")
  target_link_libraries(${name} PRIVATE
    Eigen3::Eigen
    ${OpenCV_LIBS}
    Threads::Threads
  )
  target_compile_options(${name} PRIVATE -Wall -Wextra)
  target_compile_definitions(${name} PRIVATE M04_REPOSITORY_ROOT="${M04_REPOSITORY_ROOT}")
  add_test(NAME ${name} COMMAND ${name})
  set_tests_properties(${name} PROPERTIES LABELS "m04;p1_core")
endfunction()

# g0_geometry_definition_binding：定义/类别/证据/安装严格匹配。
m04_add_test(m04_geometry_binding)

# g0_pnp_failure_and_ambiguity 与 g0_pnp_image_evidence_only 需要链接 solver.cpp，
# 在下方 solver 目标组中注册（那里才有 yaml-cpp 依赖）。

# 目录校验与 readiness 边界。
m04_add_test(m04_catalog_validation)

# solver.cpp 需要 yaml-cpp + 真实标定文件；单独目标，不混入离线组。
if(yaml-cpp_FOUND AND fmt_FOUND AND spdlog_FOUND)
  set(M04_SOLVER_SOURCES
    ${M04_OFFLINE_SOURCES}
    "${M04_REPOSITORY_ROOT}/tasks/auto_aim/solver.cpp"
    "${M04_REPOSITORY_ROOT}/tasks/auto_aim/armor.cpp"
    "${M04_REPOSITORY_ROOT}/tools/math_tools.cpp"
  )

  function(m04_add_solver_test name)
    add_executable(${name} ${name}.cpp ${M04_SOLVER_SOURCES})
    target_include_directories(${name} PRIVATE "${M04_REPOSITORY_ROOT}")
    target_link_libraries(${name} PRIVATE
      Eigen3::Eigen
      ${OpenCV_LIBS}
      fmt::fmt
      spdlog::spdlog
      yaml-cpp::yaml-cpp
      Threads::Threads
    )
    target_compile_options(${name} PRIVATE -Wall -Wextra)
    target_compile_definitions(${name} PRIVATE M04_REPOSITORY_ROOT="${M04_REPOSITORY_ROOT}")
    add_test(NAME ${name} COMMAND ${name})
    set_tests_properties(${name} PROPERTIES LABELS "m04;p1_core")
  endfunction()

  m04_add_solver_test(m04_pnp_ambiguity)
  m04_add_solver_test(m04_evidence_only)
else()
  message(WARNING
    "solver-linked M04 tests need real yaml-cpp/fmt/spdlog; they will NOT be built. "
    "Do not substitute fake headers to make this configuration appear to succeed.")
endif()
