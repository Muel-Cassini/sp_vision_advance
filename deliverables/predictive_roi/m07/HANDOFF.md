# M07 交接：调试图、有界困难样本、回放评估

**状态：源码已实现、已编译、已测试。4/4 测试通过，147 项断言，ASan+UBSan 4/4 通过。**
**没有任何一项声称精度、真实 ROI 覆盖率或硬件性能。**

---

## 1. 本阶段交付了什么

| 文件 | 类型 | 说明 |
| --- | --- | --- |
| `tasks/auto_aim/roi/debug.cpp` | 新增 | `draw_overlay`、`serialize_record`、`SampleCollector` |
| `tasks/auto_aim/data/session.cpp` | 新增 | `validate_session_split`、`make_derived_crop_manifest` |
| `tasks/auto_aim/evaluation/replay.cpp` | 新增 | `validate_comparison`、`serialize_report`、`ReplayRunner::run` |

**没有改动任何公共头文件。** `interface.patch` 为空文件。

---

## 2. 已实现且已验证

### 2.1 `draw_overlay`

- 在**独立副本**上绘制，输入图像逐像素不变（测试用 `cv::norm(NORM_INF) == 0` 验证）。
- 三类信息用可区分的视觉编码：
  - 黄色矩形 = 实际 ROI 计划；
  - 橙色细线 = 预测的候选固定支撑（**不是**实测角点）；
  - 绿色粗线 + 实心点 = 真实检测角点；
  - 红色框 + 文字 = 被拒绝的观测（标注拒绝原因符号名）。
- 空输入返回空图，不崩溃。
- 只在 `ProjectionResult` 的帧号与本帧一致时才绘制候选，避免画出过期预测。

### 2.2 `serialize_record`

- 输出单行合法 JSON（测试用括号/引号配对 + 单行 + 无 nan/inf 检查）。
- **未测量的阶段耗时一律写 `null`，绝不写 `0ms`**。测试断言输出中不含 `:0.000000`。
- 绑定本帧完整身份：`frame{stream_epoch,frame_id}`、`calibration_key`、`clock_mapping_key`、
  `time_meaning`、`time_error_bound_known`。
- 绑定版本：`weights_key`、`baseline_revision`、`association_revision`、`roi_revision`、
  `geometry_catalog_revision`、`configuration_revision`、`session_key`。
- 年龄分四项独立记录：`image_age`、`prior_age`、`observation_age`、
  `control_output_observation_age`——后两者语义不同，不能合并。
- 拒绝原因输出**符号名**（`geometry_definition_mismatch` 等），不是裸数字。
- `commit` 缺失时写 `null`，不伪造成功回执。
- 字符串做完整转义（`"`、`\`、控制字符），保证记录始终可解析。

### 2.3 `SampleCollector`

| 约束 | 实现 | 测试 |
| --- | --- | --- |
| 禁用不建目录/线程/缓存 | 构造函数在 `!enabled` 时立即返回 | 断言目录不存在 |
| 无会话键拒绝启用 | `session_key.empty()` → `enabled = false` | 断言不产出、不建目录 |
| 事件数上限 | `max_events` | 10 次尝试只留 ≤3 |
| 磁盘字节上限 | `max_total_bytes` | 写入 ≤800 字节后全部 drop |
| 内存字节上限 | `max_buffer_bytes` | 缓存 ≤70000 字节 |
| 帧数上限 | `max_buffer_frames` | 缓存 ≤2 帧 |
| 事件节流 | `min_event_interval` | 5 帧 10ms 间隔只留 1 帧 |
| 不覆盖用户数据 | 只写自己命名的文件 | 用户文件字节不变 |
| 默认未标注 | 元数据固定 `"annotation":"unannotated"` | 断言字符串存在 |

- 触发条件：`miss`、`low_score`、`class_conflict`、`rejected_pose`、`lost`、`reacquired`、`periodic_full`。
- 低分阈值**必须来自配置**；未配置就不产生 `low_score` 触发，不凭空定一个数字。
- `flush()` 在锁外写盘：写盘慢/失败不阻塞主帧。
- 元数据写失败时**删除已写出的图片**，不留无法追溯的孤儿样本。
- 缓存按 FIFO 淘汰，超预算只丢最旧的，不无限增长。

### 2.4 `validate_session_split`

- 场次键必须唯一、必须已分配 split、plan 必须有 revision。
- 样本身份必须能追溯到已声明场次。
- 样本自称的 split 与 plan 不符 → 报出（这是泄漏的典型形态）。
- **同一原图哈希出现在两个不同场次 → 报为 cross-split leak**，并在消息里带上触发原因。
- 同一原图在同一场次内重复 → 不报（这是正常的连续帧）。
- 所有问题都是描述性文本，不是裸标志位。

### 2.5 `make_derived_crop_manifest`

- 派生裁剪继承：`session_key`、`split`、`frame key`、`original_hash`。
- **强制 `annotation = unannotated`**：裁剪/增强不产生标签。
- 绝不重新分配 split。

### 2.6 `validate_comparison`

锁定的公共资产（任一不同即拒绝）：`weights_key`、`geometry_catalog_revision`、
`calibration_key`、`time_mapping_key`、`localization_policy_key`、`noise_policy_key`、
`association_policy_key`、`config_key`、`hardware_key`、`backend_key`、
`model_variant_manifest_key`、`recording_manifest`、`independent_annotations`、`session_keys`。

另外拒绝：
- 跨验证域比较（合成 vs 录像 vs 目标硬件 vs 实车）；
- 路径与自身比较；
- 两条 corrected 路径比较时未声明"只改一个因素"。

### 2.7 `serialize_report` / `ReplayRunner::run`

- 无标签指标（`labeled_recall`、`keypoint_error_px`、`labeled_roi_coverage`）保持 `null`。
- **非硬件域（`synthetic` / `recorded_video`）强制清空 P50/P95/P99 与切档峰值**，即使调用方硬塞了数值。
- `ReplayRunner::run` 在 M06 到位前**明确标注 `evidence_key = "not_executed:P1_software_only"`**，
  所有指标为 `nullopt`，`frames = 0`——不伪装成"跑过了、结果为零"。
- 每个 `ReplayRunner` 实例持有独立 `State`，不可拷贝。

### 2.8 测试（`tests/predictive_roi/implementation/m07/`）

| 测试 | 断言 | 覆盖的验收 ID |
| --- | --- | --- |
| `m07_debug_record` | 34 | 调试图只读、JSONL 合法、未测耗时 `null` |
| `m07_sample_budget` | 34 | `g3_bounded_sample_collection`、`g3_sample_buffer_budget` |
| `m07_session_split` | 20 | `g4_session_split_and_manifest` |
| `m07_replay_scope` | 59 | `g4_replay_isolation_and_metric_scope` |

**负对照实验（5 项，全部有效）**：

| 破坏 | 失败测试 | 失败项 |
| --- | --- | --- |
| 未测量耗时写 `0.000000` | `m07_debug_record` | 5 |
| 禁用时仍创建目录 | `m07_sample_budget` | 1 |
| 忽略磁盘字节上限 | `m07_sample_budget` | 1 |
| 不报告跨场次重复原图 | `m07_session_split` | 2 |
| 不区分验证域输出硬件指标 | `m07_replay_scope` | 4 |

---

## 3. 已实现但**未**验证

| 项目 | 原因 |
| --- | --- |
| `ReplayRunner::run` 的真实闭环 | 依赖 M06 的 `FrameProcessor`/调度器/控制历史。当前实现只交付报告/比较/数据软件部分，明确标注未执行 |
| `draw_overlay` 的真实图像观感 | 只在合成黑图上验证"确实画了东西"，未在真实录像上评估可读性 |
| 样本采集的并发压力 | 当前实现单线程 flush；未做多线程涌入下的长时间稳定性测试 |
| `SampleCollector` 的前后片段（`pre_event_duration` / `post_event_duration`） | 配置字段存在，但环形缓冲区的前后片段拼接尚未实现（当前只存触发帧本身） |
| `periodic_full` 触发的真实语义 | 依赖 M06 的调度器周期性全图判定 |

---

## 4. 缺资产 / 平台未验证

- **真实录像与独立标注**：完全没有。不得凭空生成，也不得用合成数据冒充。
- **目标硬件延迟**：未在任何目标设备上运行。`end_to_end_p50/p95/p99` 与 `switch_peak_ms` 只有 `target_hardware` / `vehicle` 域才允许有值，当前无此类数据。
- **真实 ROI 覆盖率**：需要独立标注才能计算，没有。
- 根 `CMakeLists.txt` 仍因 `io/CMakeLists.txt:25` 的 `Unsupported architecture: arm64!` 无法整体配置（既有问题，未绕过）。

---

## 5. 复现命令

```bash
SP_VISION_DEP_RUNNER="/Users/angelina/Documents/ChatGPT/RobotMaster/sp_vision_25/dev/dependencies/run.py"

python3 "$SP_VISION_DEP_RUNNER" cmake -S tests/predictive_roi/implementation/m07 -B build/implementation-m07 -G Ninja
python3 "$SP_VISION_DEP_RUNNER" cmake --build build/implementation-m07 --parallel 2
python3 "$SP_VISION_DEP_RUNNER" ctest --test-dir build/implementation-m07 --output-on-failure

# ASan + UBSan
python3 "$SP_VISION_DEP_RUNNER" cmake -S tests/predictive_roi/implementation/m07 \
  -B build/implementation-m07-asan -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" \
  -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined"
python3 "$SP_VISION_DEP_RUNNER" cmake --build build/implementation-m07-asan --parallel 2
python3 "$SP_VISION_DEP_RUNNER" ctest --test-dir build/implementation-m07-asan --output-on-failure
```

实测结果：两套均为 `100% tests passed, 0 tests failed out of 4`。

---

## 6. 给 M06 的接口事实

- `DebugRecord` 需要 M06 填充：`plan`、`feedback`（各项计数）、`commit`、`timings`、年龄四项。
- `SampleCollector::consider` 依赖 `DetectionFrame.executed_mode` 与 `Reason` 判定触发条件；
  `skip` 模式不产生 `miss` 触发（跳过不等于漏检）。
- **`StageTimings` 的每个字段都是 `optional`**：M06 没实际测量的阶段必须保持 `nullopt`，
  序列化会写 `null`。不要为了"字段齐全"填 0。
- `ReplayRunner` 尚未接管帧循环；M06 交付后需要在 `run()` 内为每条路径建立独立
  `FrameProcessor` + 调度器 + 控制历史，且**同一帧不得在同一实例上更新两次**。

---

## 7. 明确未实现

1. `SampleTrigger` 的前后片段窗口（`pre_event_duration` / `post_event_duration`）——
   字段已存在，但环形缓冲区拼接未实现。
2. `ReplayRunner` 的真实帧驱动 —— 依赖 M06。
3. 调试图的分辨率自适应/字体缩放 —— 当前用固定字号。
