#include "session.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace auto_aim::data
{
namespace
{
const char * to_string(DatasetSplit split)
{
  switch (split) {
    case DatasetSplit::unassigned: return "unassigned";
    case DatasetSplit::training: return "training";
    case DatasetSplit::validation: return "validation";
    case DatasetSplit::test: return "test";
  }
  return "unassigned";
}

const char * to_string(SampleTrigger trigger)
{
  switch (trigger) {
    case SampleTrigger::miss: return "miss";
    case SampleTrigger::low_score: return "low_score";
    case SampleTrigger::class_conflict: return "class_conflict";
    case SampleTrigger::rejected_pose: return "rejected_pose";
    case SampleTrigger::lost: return "lost";
    case SampleTrigger::reacquired: return "reacquired";
    case SampleTrigger::periodic_full: return "periodic_full";
  }
  return "unknown";
}

// 会话键必须在 plan 与 samples 里完全一致；用 (session_key) 作为唯一身份。
bool split_of(
  const std::map<std::string, DatasetSplit> & declared, const std::string & session_key,
  DatasetSplit & out)
{
  const auto it = declared.find(session_key);
  if (it == declared.end()) return false;
  out = it->second;
  return true;
}

}  // namespace

std::vector<std::string> validate_session_split(
  const SessionSplitPlan & plan, const std::vector<SampleManifestEntry> & samples)
{
  std::vector<std::string> issues;

  if (plan.revision.empty()) {
    issues.push_back("session split plan has no revision; splits would not be reproducible");
  }

  // 1. 场次键必须唯一，且必须有明确 split。
  std::map<std::string, DatasetSplit> declared;
  for (const auto & session : plan.sessions) {
    if (session.session_key.empty()) {
      issues.push_back("a session in the plan has an empty session_key");
      continue;
    }
    if (session.split == DatasetSplit::unassigned) {
      issues.push_back(
        "session '" + session.session_key + "' is unassigned; every captured session needs a split");
      continue;
    }
    const auto inserted = declared.emplace(session.session_key, session.split);
    if (!inserted.second) {
      issues.push_back("session '" + session.session_key + "' is declared more than once");
    }
  }

  // 2. 每条样本必须能追溯到已声明场次，且其 split 与场次一致。
  //    这是"先按拍摄场次分集，再裁剪/增强"的强制点。
  std::map<std::string, DatasetSplit> sample_split;
  std::map<std::string, std::string> session_of_hash;

  for (const auto & sample : samples) {
    if (sample.session.session_key.empty()) {
      issues.push_back("a sample has no session_key");
      continue;
    }

    DatasetSplit session_split = DatasetSplit::unassigned;
    if (!split_of(declared, sample.session.session_key, session_split)) {
      issues.push_back(
        "sample references undeclared session '" + sample.session.session_key + "'");
      continue;
    }
    if (sample.session.split != session_split) {
      issues.push_back(
        "sample in session '" + sample.session.session_key + "' claims split '" +
        to_string(sample.session.split) + "' but the plan assigns '" + to_string(session_split) +
        "'");
    }

    // 3. 同一 session_key 不能出现在两个 split 中（已由唯一性覆盖），
    //    但同一原图哈希也不能跨场次——那意味着同一张图被两次采集并分到不同集。
    if (!sample.original_hash.empty()) {
      const auto it = session_of_hash.find(sample.original_hash);
      if (it != session_of_hash.end() && it->second != sample.session.session_key) {
        std::string trigger_list;
        for (std::size_t i = 0; i < sample.triggers.size(); ++i) {
          if (i != 0) trigger_list += '|';
          trigger_list += to_string(sample.triggers[i]);
        }
        issues.push_back(
          "identical original image appears in two different sessions ('" + it->second + "' and '" +
          sample.session.session_key + "', triggers: " + trigger_list +
          "); this leaks across splits");
      } else {
        session_of_hash.emplace(sample.original_hash, sample.session.session_key);
      }
    }

    // 4. 派生裁剪必须留在原图所在场次（不能靠路径推断，只能靠样本自身的 session）。
    if (sample.derived_crop_paths.empty() && sample.annotation == AnnotationStatus::independently_reviewed) {
      // 独立复核过的样本没有派生裁剪并不错误，只提示来源。
      continue;
    }



    const auto existing = sample_split.find(sample.session.session_key);
    if (existing != sample_split.end() && existing->second != sample.session.split) {
      issues.push_back(
        "session '" + sample.session.session_key + "' appears under two splits");
    } else {
      sample_split.emplace(sample.session.session_key, sample.session.split);
    }
  }

  return issues;
}

SampleManifestEntry make_derived_crop_manifest(
  const SampleManifestEntry & original, const std::vector<std::string> & derived_paths)
{
  SampleManifestEntry derived = original;

  // 派生裁剪继承原图身份与场次，绝不重新分配 split。
  derived.derived_crop_paths = derived_paths;

  // 派生样本永远不是标注真值：裁剪/增强不产生标签。
  derived.annotation = AnnotationStatus::unannotated;

  // 派生样本的触发原因继承原图，因为它是同一个失败事件的另一种视图。
  return derived;
}

}  // namespace auto_aim::data
