cmake_minimum_required(VERSION 3.16)
project(predictive_roi_implementation_m00 LANGUAGES CXX)

# M00 真实可运行离线测试入口。
# 只依赖标准库 + 框架头文件；不链接相机/CAN/ROS2/OpenVINO，不发送任何命令。
# 目标：验证 M00 契约（CONTRACT_DECISIONS v1）在真实头文件层面成立，
# 并给出可在 CI 中实际执行、带退出码的证据。行为算法测试由各模块补齐。

enable_testing()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

get_filename_component(ROI_REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
message(STATUS "M00 repository root: ${ROI_REPOSITORY_ROOT}")

# 阶段3：离线核心需要真实依赖（Eigen/OpenCV/yaml-cpp/fmt/spdlog）。
# 缺失时明确报告未启用，不用空实现替代。
find_package(Eigen3 QUIET)
find_package(OpenCV QUIET)
find_package(fmt QUIET)
find_package(spdlog QUIET)
# 注意：yaml-cpp 必须在这里就查找。若像原先那样延后到文件后半段，
# 上面的可用性判断会读到未定义变量，从而把核心目标静默跳过。
find_package(yaml-cpp QUIET)
set(M00_CORE_AVAILABLE FALSE)
if(Eigen3_FOUND AND OpenCV_FOUND AND fmt_FOUND AND spdlog_FOUND AND yaml-cpp_FOUND)
  set(M00_CORE_AVAILABLE TRUE)
else()
  message(WARNING
    "M00 offline core NOT built: missing deps "
    "(Eigen3=${Eigen3_FOUND} OpenCV=${OpenCV_FOUND} fmt=${fmt_FOUND} "
    "spdlog=${spdlog_FOUND} yaml-cpp=${yaml-cpp_FOUND}). "
    "报告为未启用，不以替身通过。")
endif()

# 冻结基线快照（M00 bootstrap 产物）；缺失时相关用例明确失败而不是静默跳过。
set(M00_SNAPSHOT_JSON
  "${ROI_REPOSITORY_ROOT}/docs/predictive_roi/implementation_prompts/SOURCE_SNAPSHOT.json"
  CACHE FILEPATH "SOURCE_SNAPSHOT.json used to verify the frozen baseline")
set(M00_FROZEN_COPY
  "${ROI_REPOSITORY_ROOT}/build/predictive_roi/m00-frozen"
  CACHE PATH "Frozen copy of the V4 dirty working tree")
set(M00_DELIVERABLE_DIR
  "${ROI_REPOSITORY_ROOT}/deliverables/predictive_roi/m00"
  CACHE PATH "M00 deliverable directory")

# ---------------------------------------------------------------------------
# 契约头文件层：仅标准库
# ---------------------------------------------------------------------------
add_library(m00_contract_headers INTERFACE)
target_include_directories(m00_contract_headers INTERFACE "${ROI_REPOSITORY_ROOT}")
# core/time_alignment.hpp 通过 public 接口引入 Eigen 类型；依赖必须从这里
# 传播，不能依赖全局 include 或各测试自己碰巧找到。
if(TARGET Eigen3::Eigen)
  target_link_libraries(m00_contract_headers INTERFACE Eigen3::Eigen)
else()
  target_include_directories(m00_contract_headers INTERFACE
    "${ROI_REPOSITORY_ROOT}/.deps/env/include/eigen3")
endif()

set(M00_WARNINGS)
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
  set(M00_WARNINGS -Wall -Wextra -Werror -pedantic)
endif()

function(m00_add_test name)
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE m00_contract_headers)
  target_compile_options(${name} PRIVATE ${M00_WARNINGS})
  target_compile_definitions(${name} PRIVATE
    M00_REPOSITORY_ROOT="${ROI_REPOSITORY_ROOT}"
    M00_SNAPSHOT_JSON="${M00_SNAPSHOT_JSON}"
    M00_FROZEN_COPY="${M00_FROZEN_COPY}"
    M00_DELIVERABLE_DIR="${M00_DELIVERABLE_DIR}"
    M00_CXX_COMPILER_ID="${CMAKE_CXX_COMPILER_ID}"
    M00_CXX_COMPILER_VERSION="${CMAKE_CXX_COMPILER_VERSION}")
  add_test(NAME ${name} COMMAND ${name})
  set_tests_properties(${name} PROPERTIES LABELS "m00;contract;p0_bootstrap")
endfunction()

# 契约静态断言：真实头文件中的维度、枚举、默认值与不变式。
m00_add_test(m00_contract_invariants)
# 冻结基线校验：对冻结副本逐文件复算 SHA256 并复原 snapshot_id。
m00_add_test(m00_frozen_baseline_verify)
# 配置契约：不变量与「启动期硬拒绝」规则在数据类型层面可表达且默认安全。
m00_add_test(m00_config_contract)

# ---------------------------------------------------------------------------
# 可选：yaml-cpp 真实解析回归（存在依赖时启用，否则明确标记为未启用）
# ---------------------------------------------------------------------------
find_package(yaml-cpp QUIET)
if(yaml-cpp_FOUND)
  m00_add_test(m00_yaml_schema_probe)
  # 必须链接带命名空间的 IMPORTED 目标，否则不会传播 INTERFACE_INCLUDE_DIRECTORIES。
  if(TARGET yaml-cpp::yaml-cpp)
    target_link_libraries(m00_yaml_schema_probe PRIVATE yaml-cpp::yaml-cpp)
  else()
    target_link_libraries(m00_yaml_schema_probe PRIVATE yaml-cpp)
    target_include_directories(m00_yaml_schema_probe PRIVATE ${YAML_CPP_INCLUDE_DIR})
  endif()
  set_tests_properties(m00_yaml_schema_probe PROPERTIES LABELS "m00;config;p0_bootstrap;yaml")
else()
  message(WARNING
    "yaml-cpp not found: m00_yaml_schema_probe is NOT built. "
    "This is reported as 未启用 rather than silently passed.")
endif()

# ---------------------------------------------------------------------------
# 阶段2：配置加载与启动门控 —— 链接 M00 的真实实现，不使用测试替身
# ---------------------------------------------------------------------------
# 这两个源文件是 M00 的自有实现；测试直接编译它们，
# 保证测的是真实 load_*/validate_*，而不是替身。
# config/runtime 的校验是唯一实现，且必须调用模块的校验器；这些校验器
# 不能为了链接方便复制一份，因此把真实 TU 一起编进本测试。
set(M00_CONFIG_SOURCES
  "${ROI_REPOSITORY_ROOT}/tasks/auto_aim/roi/config.cpp"
  "${ROI_REPOSITORY_ROOT}/tasks/auto_aim/runtime/configuration.cpp")

if(yaml-cpp_FOUND)
  if(M00_CORE_AVAILABLE)
    # 复用同一个可链接核心，避免为链接再复制一份校验器实现。
    add_executable(m00_config_loader m00_config_loader.cpp)
    target_include_directories(m00_config_loader PRIVATE "${ROI_REPOSITORY_ROOT}")
    set(M00_REPO "${ROI_REPOSITORY_ROOT}")
    include("${CMAKE_CURRENT_SOURCE_DIR}/cmake/offline_core.cmake")
    m00_add_offline_core(m00_config_core)
    target_link_libraries(m00_config_loader PRIVATE m00_config_core)
  else()
    add_executable(m00_config_loader m00_config_loader.cpp ${M00_CONFIG_SOURCES})
    target_include_directories(m00_config_loader PRIVATE "${ROI_REPOSITORY_ROOT}")
  endif()
  if(TARGET Eigen3::Eigen)
    target_link_libraries(m00_config_loader PRIVATE Eigen3::Eigen)
  else()
    target_include_directories(m00_config_loader PRIVATE
      "${ROI_REPOSITORY_ROOT}/.deps/env/include/eigen3")
  endif()
  # 校验器 TU 头文件里引用 Solver/观测类型，因此需要 OpenCV 头文件；
  # 这里仍不启用相机/推理，只是让真实符号能编进来。
  if(OpenCV_FOUND)
    target_include_directories(m00_config_loader PRIVATE
      "${ROI_REPOSITORY_ROOT}/.deps/env/include/opencv4")
    target_link_libraries(m00_config_loader PRIVATE
      opencv_core opencv_calib3d opencv_imgproc)
  endif()
  if(fmt_FOUND)
    target_link_libraries(m00_config_loader PRIVATE fmt::fmt)
  endif()
  if(spdlog_FOUND)
    target_link_libraries(m00_config_loader PRIVATE spdlog::spdlog)
  endif()
  if(TARGET yaml-cpp::yaml-cpp)
    target_link_libraries(m00_config_loader PRIVATE yaml-cpp::yaml-cpp)
  else()
    target_link_libraries(m00_config_loader PRIVATE yaml-cpp)
    target_include_directories(m00_config_loader PRIVATE ${YAML_CPP_INCLUDE_DIR})
  endif()
  target_compile_options(m00_config_loader PRIVATE ${M00_WARNINGS})
  target_compile_definitions(m00_config_loader PRIVATE
    M00_REPOSITORY_ROOT="${ROI_REPOSITORY_ROOT}")
  add_test(NAME m00_config_loader COMMAND m00_config_loader)
  # 测试会在 build 目录写临时 yaml 夹具，因此固定工作目录。
  set_tests_properties(m00_config_loader PROPERTIES
    LABELS "m00;config;p1_implementation"
    WORKING_DIRECTORY "${CMAKE_BINARY_DIR}")
else()
  message(WARNING
    "yaml-cpp not found: m00_config_loader is NOT built. "
    "配置加载的真实行为测试因此未启用。")
endif()

# ---------------------------------------------------------------------------
# 阶段3：可链接离线核心 —— 真实算法库 + 真实链接/运行验证
# ---------------------------------------------------------------------------
if(M00_CORE_AVAILABLE)
  set(M00_REPO "${ROI_REPOSITORY_ROOT}")
  include("${CMAKE_CURRENT_SOURCE_DIR}/cmake/offline_core.cmake")
  m00_add_offline_core(m00_offline_core)

  # 真实链接验证：实例化核心库里的类型并调用真实符号，证明不是"能编译但链不上"。
  add_executable(m00_core_link_check m00_core_link_check.cpp)
  target_link_libraries(m00_core_link_check PRIVATE m00_offline_core)
  target_compile_definitions(m00_core_link_check PRIVATE
    M00_REPOSITORY_ROOT="${ROI_REPOSITORY_ROOT}")
  add_test(NAME m00_core_link_check COMMAND m00_core_link_check)
  set_tests_properties(m00_core_link_check PROPERTIES
    LABELS "m00;core;p2_implementation"
    WORKING_DIRECTORY "${CMAKE_BINARY_DIR}")
else()
  message(WARNING "离线核心目标未构建；m00_core_link_check 未启用。")
endif()

# G4 能力隔离：请求启用必须被拒绝，且核心库不得包含 G4 符号（D-6）。
if(M00_CORE_AVAILABLE)
  add_executable(m00_core_isolation m00_core_isolation.cpp)
  target_link_libraries(m00_core_isolation PRIVATE m00_offline_core)
  add_test(NAME m00_core_isolation COMMAND m00_core_isolation)
  set_tests_properties(m00_core_isolation PROPERTIES
    LABELS "m00;core;p2_implementation"
    WORKING_DIRECTORY "${CMAKE_BINARY_DIR}")
endif()

# 阶段4：验收 ID 注册一致性审计（53 项四源比对 + 无人偷改 Skipped 为通过）。
m00_add_test(m00_registration_audit)
set_tests_properties(m00_registration_audit PROPERTIES
  LABELS "m00;registration;p3_audit"
  WORKING_DIRECTORY "${CMAKE_BINARY_DIR}")
