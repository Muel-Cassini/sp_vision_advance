// M07 验收：g4_session_split_and_manifest
//
// 核心命题：
//   - split 按**拍摄场次**分配，同一场次不跨集；
//   - 相邻帧/派生裁剪跟随原图在场次内，不能漏到别的 split；
//   - 样本默认 unannotated，派生裁剪继承原图身份但绝不获得标签；
//   - 同一原图两次出现在不同场次属于泄漏，必须被报出。
#include <cstdio>
#include <string>
#include <vector>

#include "tasks/auto_aim/data/session.hpp"

namespace
{
int g_checks = 0;
int g_failures = 0;

void check(bool ok, const std::string & what)
{
  ++g_checks;
  if (!ok) {
    ++g_failures;
    std::printf("FAIL %s\n", what.c_str());
  }
}

bool contains(const std::vector<std::string> & issues, const std::string & needle)
{
  for (const auto & issue : issues) {
    if (issue.find(needle) != std::string::npos) return true;
  }
  return false;
}

auto_aim::data::SessionMetadata session(
  const std::string & key, auto_aim::data::DatasetSplit split)
{
  auto_aim::data::SessionMetadata s;
  s.session_key = key;
  s.camera_key = "cam_main";
  s.geometry_evidence_key = "synthetic_test_asset";
  s.split = split;
  return s;
}

auto_aim::data::SampleManifestEntry sample(
  const std::string & session_key, auto_aim::data::DatasetSplit split, std::uint64_t frame_id,
  const std::string & hash)
{
  auto_aim::data::SampleManifestEntry entry;
  entry.key.stream_epoch = 1;
  entry.key.frame_id = frame_id;
  entry.session = session(session_key, split);
  entry.original_hash = hash;
  entry.original_image_path = "/tmp/" + session_key + "/" + std::to_string(frame_id) + ".png";
  entry.metadata_path = "/tmp/" + session_key + "/" + std::to_string(frame_id) + ".json";
  entry.triggers = {auto_aim::data::SampleTrigger::miss};
  entry.annotation = auto_aim::data::AnnotationStatus::unannotated;
  return entry;
}

}  // namespace

int main()
{
  using namespace auto_aim;
  using data::DatasetSplit;

  std::printf("1) a well-formed plan produces no issues\n");
  {
    data::SessionSplitPlan plan;
    plan.revision = "split_v1";
    plan.sessions = {
      session("sess_train_a", DatasetSplit::training),
      session("sess_val_a", DatasetSplit::validation),
      session("sess_test_a", DatasetSplit::test)};

    const std::vector<data::SampleManifestEntry> samples = {
      sample("sess_train_a", DatasetSplit::training, 1, "hash_a1"),
      sample("sess_train_a", DatasetSplit::training, 2, "hash_a2"),
      sample("sess_val_a", DatasetSplit::validation, 10, "hash_b1"),
      sample("sess_test_a", DatasetSplit::test, 20, "hash_c1")};

    const auto issues = data::validate_session_split(plan, samples);
    check(issues.empty(), "a consistent plan must report no issues");
  }

  std::printf("2) a sample claiming the wrong split for its session is reported\n");
  {
    data::SessionSplitPlan plan;
    plan.revision = "split_v1";
    plan.sessions = {session("sess_train_a", DatasetSplit::training)};

    // 同场次的样本却声称属于 test —— 这正是"泄漏"的典型形态。
    const std::vector<data::SampleManifestEntry> samples = {
      sample("sess_train_a", DatasetSplit::test, 1, "hash_a1")};

    const auto issues = data::validate_session_split(plan, samples);
    check(!issues.empty(), "the mismatch must be reported");
    check(
      contains(issues, "claims split"), "the message names the split disagreement");
  }

  std::printf("3) an undeclared session cannot be used\n");
  {
    data::SessionSplitPlan plan;
    plan.revision = "split_v1";
    plan.sessions = {session("sess_train_a", DatasetSplit::training)};

    const std::vector<data::SampleManifestEntry> samples = {
      sample("sess_unknown", DatasetSplit::training, 1, "hash_x1")};

    const auto issues = data::validate_session_split(plan, samples);
    check(contains(issues, "undeclared session"), "an undeclared session is reported");
  }

  std::printf("4) identical original images across sessions are a leak\n");
  {
    data::SessionSplitPlan plan;
    plan.revision = "split_v1";
    plan.sessions = {
      session("sess_train_a", DatasetSplit::training),
      session("sess_test_a", DatasetSplit::test)};

    // 同一张原图被两次采集，分到两个集：必须报出。
    const std::vector<data::SampleManifestEntry> samples = {
      sample("sess_train_a", DatasetSplit::training, 1, "same_hash"),
      sample("sess_test_a", DatasetSplit::test, 2, "same_hash")};

    const auto issues = data::validate_session_split(plan, samples);
    check(!issues.empty(), "cross-session duplicate content must be reported");
    check(contains(issues, "leaks across splits"), "and named as a split leak");
  }

  std::printf("5) the same image inside one session is fine\n");
  {
    data::SessionSplitPlan plan;
    plan.revision = "split_v1";
    plan.sessions = {session("sess_train_a", DatasetSplit::training)};

    const std::vector<data::SampleManifestEntry> samples = {
      sample("sess_train_a", DatasetSplit::training, 1, "same_hash"),
      sample("sess_train_a", DatasetSplit::training, 2, "same_hash")};

    const auto issues = data::validate_session_split(plan, samples);
    check(
      !contains(issues, "leaks across splits"),
      "a repeat inside one session is not a cross-split leak");
  }

  std::printf("6) a session without a split assignment is reported\n");
  {
    data::SessionSplitPlan plan;
    plan.revision = "split_v1";
    plan.sessions = {session("sess_unassigned", DatasetSplit::unassigned)};

    const std::vector<data::SampleManifestEntry> samples = {
      sample("sess_unassigned", DatasetSplit::training, 1, "hash_u1")};

    const auto issues = data::validate_session_split(plan, samples);
    check(!issues.empty(), "an unassigned session must be reported");
    check(contains(issues, "unassigned"), "with a message naming the problem");
  }

  std::printf("7) a plan without a revision is not reproducible\n");
  {
    data::SessionSplitPlan plan;
    plan.revision.clear();
    plan.sessions = {session("sess_train_a", DatasetSplit::training)};

    const std::vector<data::SampleManifestEntry> samples = {
      sample("sess_train_a", DatasetSplit::training, 1, "hash_a1")};

    const auto issues = data::validate_session_split(plan, samples);
    check(contains(issues, "no revision"), "a missing plan revision is reported");
  }

  std::printf("8) duplicate session declarations are rejected\n");
  {
    data::SessionSplitPlan plan;
    plan.revision = "split_v1";
    plan.sessions = {
      session("sess_train_a", DatasetSplit::training),
      session("sess_train_a", DatasetSplit::validation)};

    const std::vector<data::SampleManifestEntry> samples = {
      sample("sess_train_a", DatasetSplit::training, 1, "hash_a1")};

    const auto issues = data::validate_session_split(plan, samples);
    check(contains(issues, "more than once"), "a doubly declared session is reported");
  }

  std::printf("9) derived crops inherit identity but never receive a label\n");
  {
    auto original = sample("sess_train_a", DatasetSplit::training, 5, "hash_orig");
    original.annotation = data::AnnotationStatus::independently_reviewed;

    const auto derived = data::make_derived_crop_manifest(
      original, {"/tmp/sess_train_a/5_crop0.png", "/tmp/sess_train_a/5_crop1.png"});

    check(
      derived.session.session_key == original.session.session_key,
      "the derived sample stays in the same session");
    check(
      derived.session.split == original.session.split, "and the same split");
    check(derived.key.frame_id == original.key.frame_id, "and the same frame identity");
    check(
      derived.original_hash == original.original_hash, "and keeps the original hash for tracing");
    check(
      derived.derived_crop_paths.size() == 2, "the derived paths are recorded");
    check(
      derived.annotation == data::AnnotationStatus::unannotated,
      "a derived crop must NOT inherit the annotation; crops are not labels");
  }

  std::printf("10) a derived sample does not create a new split\n");
  {
    data::SessionSplitPlan plan;
    plan.revision = "split_v1";
    plan.sessions = {session("sess_val_a", DatasetSplit::validation)};

    const auto original = sample("sess_val_a", DatasetSplit::validation, 7, "hash_v1");
    const auto derived = data::make_derived_crop_manifest(original, {"/tmp/x_crop.png"});

    const std::vector<data::SampleManifestEntry> samples = {original, derived};

    const auto issues = data::validate_session_split(plan, samples);
    check(
      !contains(issues, "leaks across splits"),
      "a derived crop of the same original is not a cross-split leak");
  }

  std::printf("11) an empty plan with empty samples is legal\n");
  {
    data::SessionSplitPlan plan;
    plan.revision = "split_v1";

    const auto issues = data::validate_session_split(plan, {});
    check(issues.empty(), "no sessions and no samples is a legal (empty) dataset");
  }

  std::printf("12) every issue is descriptive, never a bare flag\n");
  {
    data::SessionSplitPlan plan;
    plan.revision = "split_v1";
    plan.sessions = {session("sess_train_a", DatasetSplit::training)};

    const std::vector<data::SampleManifestEntry> samples = {
      sample("sess_unknown", DatasetSplit::test, 1, "hash_x")};

    for (const auto & issue : data::validate_session_split(plan, samples)) {
      check(issue.size() > 20, "the issue text explains what is wrong: '" + issue + "'");
    }
  }

  std::printf("m07_session_split: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
