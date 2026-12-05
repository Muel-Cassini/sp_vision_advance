// M00/M06/M08-M10：四个公共校验实现必须唯一且真实可链接。
//
// 该目标的唯一目的是让 linker 检查 roi::validate_pipeline_config 与
// runtime::validate_runtime_config 没有重复定义/缺失定义。它不替代行为测试：
// 两个函数都会在进程内真实调用一次。
#include <cstdio>

#include "tasks/auto_aim/roi/config.hpp"
#include "tasks/auto_aim/runtime/frame_processor.hpp"

int main()
{
  auto_aim::roi::PipelineConfig pipeline;
  auto_aim::roi::BackendCapabilities backend;
  const auto pipeline_issues = auto_aim::roi::validate_pipeline_config(pipeline, backend);

  auto_aim::runtime::RuntimeConfig runtime;
  const auto runtime_issues = auto_aim::runtime::validate_runtime_config(runtime, backend);

  std::printf(
    "validator_link_check: pipeline_issues=%zu runtime_issues=%zu\n",
    pipeline_issues.size(), runtime_issues.size());
  return 0;
}
