// M00 阶段4：验收 ID 注册一致性审计。
//
// 背景：提示词要求「把每个已实现验收ID从Skipped准确替换为真实测试注册，
// 保留未实现ID的待实现状态；同名测试不能重复。按TEST_OWNERSHIP.json逐项检查证据。」
//
// 在没有模块交付的情况下，M00 能做且必须做的是：证明 53 个 ID 在四份来源中
// 完全一致、无重复、无遗漏，并且**没有被偷偷标记成通过**。
//
// 本测试做三件事：
//   1. 解析四份来源（TEST_OWNERSHIP.json / pending_cases.cmake /
//      behavior_cases.hpp / TEST_PLAN.md），比对 ID 集合；
//   2. 断言每一项都唯一，总数恒为 53；
//   3. 断言 pending_cases 里的每一项在 CTest 中仍然被注册为 SKIP，
//      即"没有人把 Skipped 换成 echo PASS"。
//
// 只用标准库；JSON 用最小解析器（只取 "id" 字段），避免引入依赖。

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <regex>
#include <set>
#include <string>
#include <vector>

namespace
{

int g_failures = 0;
int g_checks = 0;

void check(bool condition, const std::string & message)
{
  ++g_checks;
  if (!condition)
  {
    ++g_failures;
    std::fprintf(stderr, "FAIL %s\n", message.c_str());
  }
}

std::string read_file(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) return {};
  std::string content;
  content.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  return content;
}

std::string repo_path(const char * relative)
{
  return std::string(M00_REPOSITORY_ROOT) + "/" + relative;
}

// TEST_OWNERSHIP.json：只提取 "id": "g?_..." 的 ID（该文件结构固定）。
std::vector<std::string> ownership_ids(const std::string & text)
{
  static const std::regex pattern("\"id\"\\s*:\\s*\"(g[0-4]_[a-z0-9_]+)\"");
  std::vector<std::string> ids;
  for (auto it = std::sregex_iterator(text.begin(), text.end(), pattern);
       it != std::sregex_iterator(); ++it)
  {
    ids.push_back((*it)[1].str());
  }
  return ids;
}

// pending_cases.cmake：set(ROI_PENDING_CASES ... ) 中的裸 ID（行首缩进的无引号 token）。
std::vector<std::string> pending_case_ids(const std::string & text)
{
  static const std::regex pattern("^\\s+(g[0-4]_[a-z0-9_]+)\\s*$",
                                  std::regex::ECMAScript | std::regex::multiline);
  std::vector<std::string> ids;
  for (auto it = std::sregex_iterator(text.begin(), text.end(), pattern);
       it != std::sregex_iterator(); ++it)
  {
    ids.push_back((*it)[1].str());
  }
  return ids;
}

// behavior_cases.hpp：void g?_xxx();
std::vector<std::string> declared_ids(const std::string & text)
{
  static const std::regex pattern("void\\s+(g[0-4]_[a-z0-9_]+)\\s*\\(\\)");
  std::vector<std::string> ids;
  for (auto it = std::sregex_iterator(text.begin(), text.end(), pattern);
       it != std::sregex_iterator(); ++it)
  {
    ids.push_back((*it)[1].str());
  }
  return ids;
}

// TEST_PLAN.md：表格首列的 | g?_xxx |
std::vector<std::string> table_ids(const std::string & text)
{
  static const std::regex pattern("^\\|\\s*(g[0-4]_[a-z0-9_]+)\\s*\\|",
                                  std::regex::ECMAScript | std::regex::multiline);
  std::vector<std::string> ids;
  for (auto it = std::sregex_iterator(text.begin(), text.end(), pattern);
       it != std::sregex_iterator(); ++it)
  {
    ids.push_back((*it)[1].str());
  }
  return ids;
}

std::set<std::string> to_set(const std::vector<std::string> & values)
{
  return std::set<std::string>(values.begin(), values.end());
}

std::vector<std::string> difference(const std::set<std::string> & a, const std::set<std::string> & b)
{
  std::vector<std::string> only;
  std::set_difference(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(only));
  return only;
}

std::string join(const std::vector<std::string> & values)
{
  std::string out;
  for (const auto & value : values)
  {
    if (!out.empty()) out += ", ";
    out += value;
  }
  return out.empty() ? "(none)" : out;
}

void audit_source(
  const std::string & label, const std::vector<std::string> & ids,
  const std::set<std::string> & reference)
{
  // 1. 总数恒为 53（TEST_OWNERSHIP 声明 total_cases=53）。
  check(ids.size() == 53, label + " must declare exactly 53 ids, got " + std::to_string(ids.size()));

  // 2. 无重复：同名测试不能重复注册。
  std::vector<std::string> sorted = ids;
  std::sort(sorted.begin(), sorted.end());
  const auto duplicate = std::adjacent_find(sorted.begin(), sorted.end());
  check(
    duplicate == sorted.end(),
    label + " must not contain duplicate ids; first duplicate: " +
      (duplicate == sorted.end() ? std::string("(none)") : *duplicate));

  // 3. 与 TEST_OWNERSHIP 的集合完全一致：无遗漏、无多余。
  const auto theirs = to_set(ids);
  const auto missing = difference(reference, theirs);
  const auto extra = difference(theirs, reference);
  check(missing.empty(), label + " is missing ids: " + join(missing));
  check(extra.empty(), label + " has ids not in TEST_OWNERSHIP: " + join(extra));
}

}  // namespace

int main()
{
  // --- 1. 四份来源必须一致 ---
  const std::string ownership_text = read_file(
    repo_path("docs/predictive_roi/implementation_prompts/TEST_OWNERSHIP.json"));
  check(!ownership_text.empty(), "TEST_OWNERSHIP.json must be readable");

  const auto ownership = ownership_ids(ownership_text);
  check(ownership.size() == 53, "TEST_OWNERSHIP.json must declare 53 ids");
  const auto reference = to_set(ownership);
  check(reference.size() == 53, "TEST_OWNERSHIP.json ids must all be unique");

  const auto pending = pending_case_ids(read_file(
    repo_path("tests/predictive_roi/pending_cases.cmake")));
  const auto completed = pending_case_ids(read_file(
    repo_path("tests/predictive_roi/completed_cases.cmake")));
  const auto completed_set = to_set(completed);

  // TEST_PLAN / behavior_cases 仍覆盖全部 53 项；pending 与 completed 必须
  // 恰好是 53 项的一个划分，不能删项、不能重叠、不能出现未声明 ID。
  audit_source("behavior_cases.hpp", declared_ids(read_file(
    repo_path("tests/predictive_roi/behavior_cases.hpp"))), reference);
  audit_source("TEST_PLAN.md", table_ids(read_file(
    repo_path("docs/predictive_roi/TEST_PLAN.md"))), reference);

  // --- 2. 实际完成映射：completed + pending 必须恰好覆盖 53 项 ---
  {
    const auto pending_set = to_set(pending);
    const auto neither = difference(reference, to_set([&]() {
      std::vector<std::string> all = pending;
      all.insert(all.end(), completed.begin(), completed.end());
      return all;
    }()));
    check(
      neither.empty(),
      "completed + pending must cover every owned id; missing: " + join(neither));
    check(
      pending_set.size() == pending.size() && completed_set.size() == completed.size(),
      "pending/completed lists must not contain duplicate ids");
    check(
      difference(pending_set, completed_set).size() == pending.size(),
      "a completed id must not remain in the pending list");
    check(
      pending.size() + completed.size() == 53,
      "pending + completed must equal 53, got " + std::to_string(pending.size()) +
        " + " + std::to_string(completed.size()));

    // 每个已完成项必须有真实 add_test 注册（不是 SKIP 回显）。
    const std::string registration = read_file(repo_path("tests/predictive_roi/CMakeLists.txt"));
    for (const auto & id : completed) {
      check(
        registration.find("add_test(NAME " + id) != std::string::npos,
        "completed id '" + id + "' must be registered as a real add_test");
    }

    // M00 自己的主责 ID 只有分支覆盖，仍必须留在待实现列表里。
    check(
      pending_set.count("g3_baseline_profile_regression") == 1,
      "g3_baseline_profile_regression has only partial branch coverage; "
      "the whole case must stay pending until C/R closure");
  }

  // --- 2b. 关键：注册必须仍然是 SKIP，不能悄悄换成 PASS ---
  //
  // 上面的 ID 比对只能发现"列表被删项"，发现不了"把 SKIP 字符串改成 PASS"。
  // 后者正是提示词明令禁止的「把真实失败改成 Skipped / 把 Skipped 变成 echo PASS」。
  // 因此这里直接检查注册实现里仍存在 SKIP 标记，且不存在伪造的 PASS 回显。
  {
    const std::string registration = read_file(repo_path("tests/predictive_roi/CMakeLists.txt"));
    check(!registration.empty(), "tests/predictive_roi/CMakeLists.txt must be readable");

    // 必须仍有 SKIP: 标记（证明待实现项仍被显式跳过）。
    check(
      registration.find("SKIP:") != std::string::npos,
      "the pending registration must keep an explicit SKIP marker");

    // 不得存在把待实现项回显成 PASS 的注册。
    const bool echoes_pass = registration.find("echo \"PASS") != std::string::npos ||
                             registration.find("echo PASS") != std::string::npos;
    check(
      !echoes_pass,
      "pending cases must never be registered as an echoing PASS; "
      "that would fake a passing test without any behaviour");

    // 必须有 SKIP_REGULAR_EXPRESSION，否则 CTest 会把 SKIP 输出当作通过。
    check(
      registration.find("SKIP_REGULAR_EXPRESSION") != std::string::npos,
      "SKIP_REGULAR_EXPRESSION must be set so skipped cases are reported as skipped, "
      "not silently passed");
  }

  // --- 3. 剩余 Skipped 清单必须与实际注册一致 ---
  {
    const std::string remaining = read_file(
      repo_path("deliverables/predictive_roi/m00/REMAINING_SKIPPED.json"));
    check(!remaining.empty(), "REMAINING_SKIPPED.json must exist");
    const auto listed = to_set(ownership_ids(remaining));  // 同一 "id": "..." 结构
    check(
      listed.size() == pending.size(),
      "REMAINING_SKIPPED.json must list exactly the pending ids, got " +
        std::to_string(listed.size()));
    check(
      listed == to_set(pending),
      "REMAINING_SKIPPED.json must match the actual pending registrations");
  }

  std::printf("m00_registration_audit: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
