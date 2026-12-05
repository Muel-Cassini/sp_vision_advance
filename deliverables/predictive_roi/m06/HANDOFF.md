# M06 交付说明：ROI 运行时控制与逐帧编排

- 基线快照：`f334523db462d8f2cebb110e6c5363327e486fb46561e59252295e033993c181`
- 契约版本：`M00-CONTRACT-v1`
- 分支：`codex/predictive-roi-framework`

## 1. 交付范围

本模块只实现逐帧运行时：**只读查询 → 候选投影 → 裁剪与调度 → 单路径检测编排 → 控制门控**。
不新增任何公共头文件（六个 `.hpp` 均已在 M00 冻结基线中），因此 `interface.patch` 为空文件。

| 文件 | 状态 | 说明 |
| --- | --- | --- |
| `tasks/auto_aim/roi/snapshot.cpp` | 新增 | 先验有效性检查；`predict_to_frame` 只做一次纯预测，绝不回写 |
| `tasks/auto_aim/roi/predictor.cpp` | 新增 | 候选装甲枚举/投影；支撑区域并集包围盒；越界/过大/空结果回全图 |
| `tasks/auto_aim/roi/scheduler.cpp` | 新增 | 计划决策（一次性、有序、互斥）与反馈校验 |
| `tasks/auto_aim/roi/pipeline.cpp` | 新增 | 配置校验 + `prepare_frame` + 单次检测委派 |
| `tasks/auto_aim/runtime/control.cpp` | 新增 | 控制输入年龄绑定与 Shooter 之后的二次钳制 |
| `tasks/auto_aim/runtime/frame_processor.cpp` | 新增 | 唯一 corrected 编排入口；每帧一次 `track_frame` |
| `tasks/auto_aim/aimer.cpp` | 修改 | `[7]`/`[8]` 改用具名访问器，消除下标歧义 |

## 2. 关键契约的实现位置

| 契约 | 实现 |
| --- | --- |
| 未知几何只检测 | `snapshot.cpp` 返回 `geometry_unconfirmed`；`scheduler` 转 `full_search`，推理预算仍为 1 |
| 合法 PnP 但缺 ROI 支撑点 → 继续全图跟踪 | `snapshot.cpp` 返回 `missing_roi_support`（非错误），`evaluate_geometry_readiness` 仍 `allow_pnp=true` |
| ROI 查询只读 | `predict_to_frame` 只读 `const TrackingSnapshot &`，返回新快照；测试逐字段比对原对象 |
| 每帧一次推理 | `DetectionPlan::inference_budget` 恒为 1（除 skip=0）；`update_scheduler` 拒绝 `inference_count > 1` |
| 每帧一次正式提交 | `FrameProcessor` 只调用一次 `tracker.track_frame`；`validate_commit_context` 拒绝同帧二次提交 |
| 接收时间 ≠ 曝光时间 | `observation_age` 由 `last_accepted_observation_time` 计算，与 `state_time` 严格区分 |

## 3. 提示词第 9 条算例（已逐项验证）

状态时刻 1000 ms、最后一次真实观测 984 ms、本帧图像 1016 ms：

- 查询推进 = `1016 − 1000` = **16 ms**
- 观测年龄 = `1016 − 984` = **32 ms**
- 查询**不**修改原快照（state_time / revision / 观测时刻 / 均值全部逐字段不变）

这三条分别由 `m06_snapshot_query` 的第 1、2 节与 `m06_control_age` 的第 1 节断言，
并且有两条独立的负向对照证明它们会真的失败（见第 6 节）。

## 4. 测试

```bash
python3 dev/dependencies/run.py cmake -S tests/predictive_roi/implementation/m06 \
  -B build/implementation-m06 -G Ninja
python3 dev/dependencies/run.py cmake --build build/implementation-m06 --parallel 2
python3 dev/dependencies/run.py ctest --test-dir build/implementation-m06 --output-on-failure
```

结果：**9/9 通过，332 项检查，0 失败**。

| 测试 | 检查数 | 覆盖的验收 ID |
| --- | --- | --- |
| `m06_snapshot_query` | 45 | g3_snapshot_query_no_mutation、g3_known_gimbal_rotation、g3_missing_support_pnp_continues |
| `m06_rotation_regime` | 37 | g0_named_state_rotation_symmetry |
| `m06_roi_bounds` | 62 | g3_invalid_roi_fallback、g3_support_region_feature_independence、g3_unknown_geometry_full_search |
| `m06_scheduler_plan` | 42 | g3_periodic_search_single_inference、g3_miss_switch_stale_reacquire |
| `m06_control_age` | 31 | g3_control_frame_age_binding |
| `m06_gimbal_rotation` | 15 | g3_known_gimbal_rotation |
| `m06_aimer_copy` | 26 | g3_aimer_copy_no_tracker_mutation |
| `m06_frame_loop` | 32 | g3_frame_processor_single_path、g1_skipped_frame_feedback、g2_duplicate_commit_rejected |
| `m06_display_content` | 42 | g3_display_content_not_geometry |

ASan+UBSan（`build/implementation-m06-asan`）：**9/9 通过，退出码 0**。

## 5. 无硬件合成端到端

`m06_frame_loop` 不依赖 YOLO/OpenVINO，也不伪造检测：
用真实 `Solver::reproject_armor` 生成角点 → 真实 `resolve_geometry` → 真实 PnP 多解
→ 真实 `associate_frame`/`select_initial_observation` → 真实 `Target` 提交。

已验证的逐帧事实（都是真的写入了状态，不是空转）：

- 首帧 `initialization`，`state_written=1`，revision 由 0 → 4；
- 次帧 `measurement`，revision 单调递增；
- 空帧不产生测量提交，且 `prediction_only` 不写账本；
- 未知几何空目录下 `kind != measurement` 且 `state_written=0`；
- 同帧重放第二次 `state_written=0`、`failure=duplicate_frame`、revision 不变。

## 6. 负向对照（证明测试真的会失败）

每个对照都改坏一处实现，确认对应用例转为失败，然后还原。

| # | 改动 | 失败用例 | 失败检查数 |
| --- | --- | --- | --- |
| A | 高速判定改用半径 | `m06_rotation_regime` | 5 |
| B | 观测年龄改由 `state_time` 计算 | `m06_snapshot_query` | 2 |
| C | 只投影第一个候选 | `m06_roi_bounds` | 1 |
| D | 任意已处理帧都续期观测时刻 | `m06_scheduler_plan` | 1 |
| E | 去掉反馈帧键一致性校验 | `m06_control_age` | 3 |
| F | 去掉同帧二次提交防护 | `m06_frame_loop` | 3 |

## 7. 本模块发现并修复的缺陷

1. **`FrameProcessor` 会包装旧 `track()`**：初版沿用了原整段 track 流程，造成同一帧两次跟踪。
   改为只调用一次 `Tracker::track_frame`，并把 Decider 的业务过滤/优先级显式保留在前后。
2. **`update_scheduler` 的 `config` 参数未使用**：编译器只报未使用参数，但真实问题是
   "ROI 关闭时仍可能执行 `predicted_roi`"。补上 `inconsistent_feedback` 与
   `localizer_inference_count != 0` 两条真实校验。
3. **`predictor` 只框瞄准那一块**：初版只投影当前瞄准装甲，切换目标时会裁掉新目标。
   改为并集所有候选的支撑点。
4. **`frame_processor` 复用上一帧反馈的风险**：改为 `finalize_frame_feedback` 全部由本帧
   输入构造，`tracker_call_count` 只在 `tracking != nullptr` 时为 1。

## 8. 未验证 / 未实现（如实列出）

- **`FrameProcessor` 的硬件级端到端未运行。** 它需要真实 `YOLO`（OpenVINO）与
  `omniperception::Decider`；当前工具链下 `tasks/auto_aim/detector.cpp` 无法编译
  （见第 9 条），因此只在 `prepare/detect/track/control` 的下一层做了真实串联。
- **G4 分支（分辨率池、局部网络）未启用**：`validate_pipeline_config` 会显式拒绝，
  但没有任何真实 G4 资产，故无运行验证。
- **未产生任何真实 CAN/ROS 发送**：`control.cpp` 只做权限与命令钳制，从不发送。
- **无硬件延迟 P95/P99、无准确率**：本模块没有任何真实相机或标注数据，
  因此不提供这两类数字。
- **`SampleTrigger` 的前后事件窗口**属于 M07，本模块未涉及。

## 9. 需要 M00 决策的既有缺陷（非本模块引入）

`tasks/auto_aim/detector.cpp:350` 与 `:362` 使用 `fmt::format("{}/{}", armor.name, ...)`
直接格式化 `ArmorName` 枚举。fmt 10.2.1 已移除枚举的隐式格式化，编译报
`type_is_unformattable_for<const auto_aim::ArmorName>`。该文件在冻结基线中内容相同，
属于**既有缺陷**，且不在 M06 的可改文件列表内。

影响：中央 `auto_aim` 目标的编译在此之前就被 `io/CMakeLists.txt:25` 的
`Unsupported architecture: arm64!` 拦住，因此该缺陷尚未在 CI 中显形，但它会阻碍
任何包含 `detector.cpp` 的构建。建议 M00 单列修复。

## 10. 补丁

| 补丁 | 内容 |
| --- | --- |
| `patches/source.patch` | 6 个新文件 + `aimer.cpp` 修改；对冻结基线 `git apply --check` 通过 |
| `patches/interface.patch` | 空文件（无公共接口变更） |
| `patches/build-integration.patch` | 在 M07 之后追加 6 个源文件 |

叠加顺序已验证：`m00 → m01 → m02 → m03 → m04 → m05 → m07 → m06`，
每个 `source` 与 `build-integration` 补丁都在前序补丁之上 `git apply` 成功。
（`m03`/`m04` 的 `interface.patch` 是空文件，`git apply` 对空文件报
`No valid patches in input`，这是空补丁的正常表现，不是链断裂。）
