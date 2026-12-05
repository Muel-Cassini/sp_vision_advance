#include "tasks/auto_aim/runtime/frame_processor.hpp"
int main() {
  auto_aim::runtime::RuntimeConfig config;
  // The ordinary upstream consumer is valid with new features disabled.
  if (!auto_aim::runtime::validate_runtime_config(config, {}).empty()) return 1;
  config.pipeline.profile = auto_aim::core::ExecutionProfile::corrected_baseline;
  const auto issues = auto_aim::runtime::validate_runtime_config(config, {});
  return issues.empty() ? 1 : 0; // corrected requires explicit deployment thresholds
}
