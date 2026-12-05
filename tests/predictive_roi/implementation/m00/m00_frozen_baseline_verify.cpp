// M00 冻结基线校验（bootstrap / P0）
//
// 目的：对冻结副本逐文件复算 SHA256，并用 SOURCE_SNAPSHOT.json 声明的算法
// 复原 snapshot_id。这是「bootstrap 是否真的冻结了含未跟踪 V4 文件的工作区」
// 的唯一可执行证据，不是 git HEAD 的检查。
//
// 独立性：不调用被测实现生成期望值。期望值全部来自 SOURCE_SNAPSHOT.json，
// 该文件在冻结之前就存在且不参与本次校验的写入。
//
// 依赖：本文件自带 SHA-256 实现（FIPS 180-4），因此不引入 OpenSSL/yaml-cpp。
//       JSON 读取用最小化解析器，只提取 files 与 reference_documents 两个对象。

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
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

void check_eq(std::size_t actual, std::size_t expected, const std::string & what)
{
  check(actual == expected, what + " (actual=" + std::to_string(actual) +
                              ", expected=" + std::to_string(expected) + ")");
}

// ---------------------------------------------------------------- SHA-256
class Sha256
{
public:
  Sha256()
  {
    static const std::uint32_t init[8] = {0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                                          0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
    for (int i = 0; i < 8; ++i) state_[i] = init[i];
  }

  void update(const unsigned char * data, std::size_t length)
  {
    bit_length_ += static_cast<std::uint64_t>(length) * 8u;
    for (std::size_t i = 0; i < length; ++i)
    {
      buffer_[buffer_length_++] = data[i];
      if (buffer_length_ == 64)
      {
        transform(buffer_);
        buffer_length_ = 0;
      }
    }
  }

  std::string final_hex()
  {
    const std::uint64_t bits = bit_length_;
    const unsigned char pad = 0x80;
    update(&pad, 1);
    const unsigned char zero = 0x00;
    while (buffer_length_ != 56) update(&zero, 1);
    unsigned char length_bytes[8];
    for (int i = 0; i < 8; ++i)
      length_bytes[7 - i] = static_cast<unsigned char>((bits >> (8 * i)) & 0xffu);
    // 直接写入，避免 update() 再次累加 bit_length_。
    std::memcpy(buffer_ + 56, length_bytes, 8);
    transform(buffer_);

    static const char * hex = "0123456789abcdef";
    std::string out;
    out.reserve(64);
    for (int i = 0; i < 8; ++i)
      for (int shift = 28; shift >= 0; shift -= 4)
        out.push_back(hex[(state_[i] >> shift) & 0xfu]);
    return out;
  }

private:
  static std::uint32_t rotr(std::uint32_t x, std::uint32_t n)
  {
    return (x >> n) | (x << (32u - n));
  }

  void transform(const unsigned char * block)
  {
    static const std::uint32_t k[64] = {
      0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u,
      0xab1c5ed5u, 0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu,
      0x9bdc06a7u, 0xc19bf174u, 0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu,
      0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau, 0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
      0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u, 0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu,
      0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u, 0xa2bfe8a1u, 0xa81a664bu,
      0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u, 0x19a4c116u,
      0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
      0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u,
      0xc67178f2u};

    std::uint32_t w[64];
    for (int i = 0; i < 16; ++i)
      w[i] = (static_cast<std::uint32_t>(block[i * 4]) << 24) |
             (static_cast<std::uint32_t>(block[i * 4 + 1]) << 16) |
             (static_cast<std::uint32_t>(block[i * 4 + 2]) << 8) |
             static_cast<std::uint32_t>(block[i * 4 + 3]);
    for (int i = 16; i < 64; ++i)
    {
      const std::uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      const std::uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }

    std::uint32_t a = state_[0], b = state_[1], c = state_[2], d = state_[3];
    std::uint32_t e = state_[4], f = state_[5], g = state_[6], h = state_[7];
    for (int i = 0; i < 64; ++i)
    {
      const std::uint32_t s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      const std::uint32_t ch = (e & f) ^ ((~e) & g);
      const std::uint32_t t1 = h + s1 + ch + k[i] + w[i];
      const std::uint32_t s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      const std::uint32_t t2 = s0 + maj;
      h = g; g = f; f = e; e = d + t1;
      d = c; c = b; b = a; a = t1 + t2;
    }
    state_[0] += a; state_[1] += b; state_[2] += c; state_[3] += d;
    state_[4] += e; state_[5] += f; state_[6] += g; state_[7] += h;
  }

  std::uint32_t state_[8]{};
  std::uint64_t bit_length_ = 0;
  unsigned char buffer_[64]{};
  std::size_t buffer_length_ = 0;
};

bool sha256_file(const std::string & path, std::string & out_hex)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) return false;
  Sha256 hasher;
  std::vector<unsigned char> buffer(1u << 16);
  while (in)
  {
    in.read(reinterpret_cast<char *>(buffer.data()),
            static_cast<std::streamsize>(buffer.size()));
    const std::streamsize got = in.gcount();
    if (got > 0) hasher.update(buffer.data(), static_cast<std::size_t>(got));
  }
  out_hex = hasher.final_hex();
  return true;
}

// ------------------------------------------------------- 最小 JSON 提取
// 只处理 SOURCE_SNAPSHOT.json 的实际形状：
//   "files":              { "<path>": { "sha256": "...", "bytes": N }, ... }
//   "reference_documents":{ "<path>": "...", ... }
// 不实现通用 JSON，遇到非预期结构即失败（避免"解析器猜对了"）。
std::string read_whole_file(const std::string & path, bool & ok)
{
  std::ifstream in(path, std::ios::binary);
  if (!in)
  {
    ok = false;
    return {};
  }
  std::ostringstream ss;
  ss << in.rdbuf();
  ok = true;
  return ss.str();
}

std::size_t find_key(const std::string & text, const std::string & key, std::size_t from = 0)
{
  const std::string needle = "\"" + key + "\"";
  return text.find(needle, from);
}

// 从 pos 起找到下一个 '{'，返回其配对 '}' 之后的位置。
std::size_t object_end(const std::string & text, std::size_t brace_pos)
{
  int depth = 0;
  bool in_string = false, escape = false;
  for (std::size_t i = brace_pos; i < text.size(); ++i)
  {
    const char c = text[i];
    if (in_string)
    {
      if (escape) escape = false;
      else if (c == '\\') escape = true;
      else if (c == '"') in_string = false;
      continue;
    }
    if (c == '"') in_string = true;
    else if (c == '{') ++depth;
    else if (c == '}')
    {
      if (--depth == 0) return i + 1;
    }
  }
  return std::string::npos;
}

// 解析 "path": {"sha256": "...", "bytes": N} 条目。
struct FileEntry
{
  std::string sha256;
  std::uint64_t bytes = 0;
};

std::map<std::string, FileEntry> parse_files(const std::string & text)
{
  std::map<std::string, FileEntry> out;
  const std::size_t key_pos = find_key(text, "files");
  if (key_pos == std::string::npos) return out;
  std::size_t brace = text.find('{', key_pos);
  if (brace == std::string::npos) return out;
  const std::size_t end = object_end(text, brace);
  if (end == std::string::npos) return out;

  std::size_t i = brace + 1;
  while (i < end)
  {
    const std::size_t q1 = text.find('"', i);
    if (q1 == std::string::npos || q1 >= end) break;
    const std::size_t q2 = text.find('"', q1 + 1);
    if (q2 == std::string::npos || q2 >= end) break;
    const std::string path = text.substr(q1 + 1, q2 - q1 - 1);

    const std::size_t colon = text.find(':', q2);
    if (colon == std::string::npos || colon >= end) break;
    const std::size_t obj_start = text.find('{', colon);
    if (obj_start == std::string::npos || obj_start >= end) break;
    const std::size_t obj_end = object_end(text, obj_start);
    if (obj_end == std::string::npos || obj_end > end) break;

    const std::string body = text.substr(obj_start, obj_end - obj_start);
    FileEntry entry;

    const std::size_t sha_key = find_key(body, "sha256");
    if (sha_key != std::string::npos)
    {
      const std::size_t s1 = body.find('"', body.find(':', sha_key));
      const std::size_t s2 = body.find('"', s1 + 1);
      if (s1 != std::string::npos && s2 != std::string::npos)
        entry.sha256 = body.substr(s1 + 1, s2 - s1 - 1);
    }

    const std::size_t bytes_key = find_key(body, "bytes");
    if (bytes_key != std::string::npos)
    {
      const std::size_t b1 = body.find(':', bytes_key);
      if (b1 != std::string::npos) entry.bytes = std::stoull(body.substr(b1 + 1));
    }

    out[path] = entry;
    i = obj_end;
  }
  return out;
}

std::map<std::string, std::string> parse_reference_documents(const std::string & text)
{
  std::map<std::string, std::string> out;
  const std::size_t key_pos = find_key(text, "reference_documents");
  if (key_pos == std::string::npos) return out;
  std::size_t brace = text.find('{', key_pos);
  if (brace == std::string::npos) return out;
  const std::size_t end = object_end(text, brace);
  if (end == std::string::npos) return out;

  std::size_t i = brace + 1;
  while (i < end)
  {
    const std::size_t q1 = text.find('"', i);
    if (q1 == std::string::npos || q1 >= end) break;
    const std::size_t q2 = text.find('"', q1 + 1);
    if (q2 == std::string::npos || q2 >= end) break;
    const std::string path = text.substr(q1 + 1, q2 - q1 - 1);

    const std::size_t colon = text.find(':', q2);
    if (colon == std::string::npos || colon >= end) break;
    const std::size_t v1 = text.find('"', colon);
    const std::size_t v2 = text.find('"', v1 + 1);
    if (v1 == std::string::npos || v2 == std::string::npos || v2 >= end) break;
    out[path] = text.substr(v1 + 1, v2 - v1 - 1);
    // 必须越过后一个引号，否则下一轮 find('"', i) 会再次命中同一个收尾引号而跳过条目。
    i = v2 + 1;
  }
  return out;
}

std::string json_escape(const std::string & s)
{
  std::string out;
  for (char c : s)
  {
    switch (c)
    {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default: out.push_back(c);
    }
  }
  return out;
}

}  // namespace

int main()
{
  const std::string snapshot_path = M00_SNAPSHOT_JSON;
  const std::string frozen_root = M00_FROZEN_COPY;

  std::printf("snapshot: %s\n", snapshot_path.c_str());
  std::printf("frozen  : %s\n", frozen_root.c_str());

  bool ok = false;
  const std::string snapshot_text = read_whole_file(snapshot_path, ok);
  if (!ok)
  {
    std::fprintf(stderr, "FAIL cannot read SOURCE_SNAPSHOT.json: %s\n", snapshot_path.c_str());
    return 2;
  }

  const auto files = parse_files(snapshot_text);
  const auto refs = parse_reference_documents(snapshot_text);
  check(!files.empty(), "SOURCE_SNAPSHOT.json must declare files entries");
  check(files.size() == 254, "SOURCE_SNAPSHOT.json must declare exactly 254 files");
  check(refs.size() == 7, "SOURCE_SNAPSHOT.json must declare exactly 7 reference documents");
  std::printf("declared files=%zu references=%zu\n", files.size(), refs.size());

  // --- 1. 逐文件校验冻结副本，同时记录**实际**哈希/字节数 ---
  // 记录实际值是为了让第 3 步的 snapshot_id 复算真正绑定冻结副本的内容，
  // 而不是拿 JSON 里的声明值自我验证。
  std::map<std::string, FileEntry> actual_entries;
  std::size_t missing = 0, mismatched = 0, size_mismatched = 0;
  for (const auto & [path, entry] : files)
  {
    const std::string frozen_path = frozen_root + "/" + path;
    std::string actual;
    if (!sha256_file(frozen_path, actual))
    {
      ++missing;
      if (missing <= 5) std::fprintf(stderr, "  missing: %s\n", path.c_str());
      continue;
    }
    FileEntry actual_entry;
    actual_entry.sha256 = actual;
    std::ifstream sized(frozen_path, std::ios::binary | std::ios::ate);
    if (sized) actual_entry.bytes = static_cast<std::uint64_t>(sized.tellg());
    actual_entries[path] = actual_entry;

    if (actual != entry.sha256)
    {
      ++mismatched;
      if (mismatched <= 5)
        std::fprintf(stderr, "  hash mismatch: %s expected=%s actual=%s\n", path.c_str(),
                     entry.sha256.c_str(), actual.c_str());
    }
    if (actual_entry.bytes != entry.bytes)
    {
      ++size_mismatched;
      if (size_mismatched <= 5)
        std::fprintf(stderr, "  size mismatch: %s expected=%llu actual=%llu\n", path.c_str(),
                     static_cast<unsigned long long>(entry.bytes),
                     static_cast<unsigned long long>(actual_entry.bytes));
    }
  }
  check_eq(missing, 0, "every snapshot file must exist in the frozen copy");
  check_eq(mismatched, 0, "every frozen file must match its declared sha256");
  check_eq(size_mismatched, 0, "every frozen file must match its declared byte size");

  // --- 2. 参考文档校验（在源仓库，不在冻结副本内） ---
  std::map<std::string, std::string> actual_refs;
  std::size_t ref_missing = 0, ref_mismatched = 0;
  for (const auto & [path, expected] : refs)
  {
    std::string actual;
    const std::string full = std::string(M00_REPOSITORY_ROOT) + "/" + path;
    if (!sha256_file(full, actual))
    {
      ++ref_missing;
      std::fprintf(stderr, "  reference missing: %s\n", path.c_str());
      continue;
    }
    actual_refs[path] = actual;
    if (actual != expected)
    {
      ++ref_mismatched;
      std::fprintf(stderr, "  reference mismatch: %s\n", path.c_str());
    }
  }
  check_eq(ref_missing, 0, "every reference document must exist");
  check_eq(ref_mismatched, 0, "every reference document must match its declared sha256");

  // --- 3. 用声明的算法复原 snapshot_id ---
  // 算法：SHA256(UTF-8 json.dumps({files, reference_documents},
  //        sort_keys=True, ensure_ascii=False, separators=(',',':')))
  // 即 {"files":{"path":{"bytes":N,"sha256":"..."},...},"reference_documents":{...}}
  // 键序为字典序：files < reference_documents；条目内 bytes < sha256。
  // 关键：files 用**冻结副本的实际内容**重建，reference_documents 用源仓库的实际内容重建。
  // 这样 snapshot_id 才真正验证“这份冻结副本 == 声明的快照”，而不是声明自证。
  std::ostringstream canonical;
  canonical << "{\"files\":{";
  bool first = true;
  for (const auto & [path, entry] : actual_entries)  // std::map 已按 key 排序
  {
    if (!first) canonical << ',';
    first = false;
    canonical << '"' << json_escape(path) << "\":{\"bytes\":" << entry.bytes << ",\"sha256\":\""
              << entry.sha256 << "\"}";
  }
  canonical << "},\"reference_documents\":{";
  first = true;
  for (const auto & [path, sha] : actual_refs)
  {
    if (!first) canonical << ',';
    first = false;
    canonical << '"' << json_escape(path) << "\":\"" << sha << "\"";
  }
  canonical << "}}";

  const std::string canonical_text = canonical.str();
  Sha256 hasher;
  hasher.update(reinterpret_cast<const unsigned char *>(canonical_text.data()),
                canonical_text.size());
  const std::string recomputed = hasher.final_hex();

  // 声明的 snapshot_id 从文件中提取。
  std::string declared;
  const std::size_t sid_key = find_key(snapshot_text, "snapshot_id");
  if (sid_key != std::string::npos)
  {
    const std::size_t c = snapshot_text.find(':', sid_key);
    const std::size_t s1 = snapshot_text.find('"', c);
    const std::size_t s2 = snapshot_text.find('"', s1 + 1);
    if (c != std::string::npos && s1 != std::string::npos && s2 != std::string::npos)
      declared = snapshot_text.substr(s1 + 1, s2 - s1 - 1);
  }

  std::printf("declared   snapshot_id: %s\n", declared.c_str());
  std::printf("recomputed snapshot_id: %s\n", recomputed.c_str());
  check(!declared.empty(), "snapshot_id must be present in SOURCE_SNAPSHOT.json");
  check(
    declared == recomputed,
    "snapshot_id recomputed from the frozen copy must equal the declared value");

  // 已知固定值：冻结基线必须仍是 M00 bootstrap 认领的那一版，
  // 防止后续有人改快照却沿用旧契约。
  check(
    declared == "f334523db462d8f2cebb110e6c5363327e486fb46561e59252295e033993c181",
    "frozen baseline must remain the M00-CONTRACT-v1 snapshot");

  std::printf("m00_frozen_baseline_verify: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
