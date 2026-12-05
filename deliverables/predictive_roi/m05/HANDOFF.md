# M05 交接：观测连接、创新检验、关联与初始化提交

**状态：源码已实现、已编译、已测试。5/5 测试通过，175 项断言，ASan+UBSan 5/5 通过。**
**没有任何一项声称精度或硬件性能。**

---

## 1. 本阶段交付了什么

| 文件 | 类型 | 说明 |
| --- | --- | --- |
| `tasks/auto_aim/observation/association.cpp` | 新增 | 观测批次连接、先验创新统计、联合一对一关联、候选后验计算、首次观测选择 |
| `tasks/auto_aim/observation/initialization.cpp` | 新增 | 初始化候选构造与配置校验 |
| `tasks/auto_aim/tracker.cpp` | 修改（追加） | `estimator_snapshot`、`track_frame`：D-2 五选一事务 |

**没有改动任何公共头文件。** `interface.patch` 为空文件。

---

## 2. 已实现且已验证

### 2.1 `build_observation_batch`（`association.cpp`）

- 只按 `observation_id` 连接最终角点与原图证据。**列表位置不传递身份，同号码也不是身份。**
- 证据索引用 `std::map<ObservationId, ...>`；重复 ID → `duplicate_id`。
- 帧键不符 → `frame_mismatch`（整批拒绝）。
- 装甲缺少 `observation_id` → `unmatched`（该条拒绝，其余继续）。
- 角点/中心/检测框一律取自 Decider 过滤后的 `Armor.points`，不读原始证据的角点。
- 非有限角点 → `invalid_geometry`；鞋带面积 ≤ 1.0 px² → 判为退化。
- 空批次是合法结果（用于纯预测帧）。

### 2.2 `evaluate_prior_innovation`

- 计算 `S = H P Hᵀ + R`，用 `Eigen::LLT` 求解 `S⁻¹r`，`nis = rᵀ S⁻¹ r`。
- 4 自由度阈值：0.90 → `7.779440`，0.95 → **`9.487729`**，0.99 → `13.276704`；其余概率返回 NaN，调用方据此拒绝。
- 未配置 `nis_upper_probability` 时返回 `nullopt`——**绝不套用默认阈值**。
- 输入非有限或 S 非正定 → 返回 `nullopt`，不修补。
- 函数是只读的：测试验证它不会改动传入的 `P`。

### 2.3 `select_initial_observation`

- 只挑"有对应检测 + 测量有限 + 深度为正 + 重投影/深度阈值合格 + `geometry_key` 非空"的 PnP 解。
- 多个候选取重投影误差最小者；**不引入任何"看起来更像目标"的业务偏好**。
- 无先验时不做 NIS——按要求，首次发现不强行创新检验。

### 2.4 `associate_frame`

- 对**所有**合法模型索引求 NIS 取最小，再按 NIS 升序做贪心一对一分配，`used_observations` / `used_models` 双集合保证唯一性。
- 同一观测的多个 PnP 解是**备选**，不是多条观测：`observation_id` 相同即不可能产生两个匹配。
- 强制 `max_reprojection_error_px` 与 `min_camera_depth_m`。
- `hypothesis.geometry_key` ≠ 先验的 `model.geometry.definition_key` → `geometry_definition_mismatch`。
- 未匹配的观测记入 `rejected`，**不静默丢弃**。
- `armor_count ∉ {2,3,4}` → 全部记为 `unmatched`，不做任何关联。

### 2.5 `apply_accepted_observations`

- 返回候选，不写状态、不产生账本副作用、不做第二次运动预测。
- 逐条在当前后验上重新计算 `observe`/`jacobian`（顺序融合），R 优先取标定值，否则用 legacy 公式。
- 一个 `measurement` 事务中可有多块装甲各自贡献一次。
- 任何非有限中间量 → `update_failed` / `invalid_covariance`，**不留部分写入**。
- 后验携带 `accepted.key` / `accepted.image_time`（见 §3 缺陷 1）。

### 2.6 `make_initial_estimate`（`initialization.cpp`）

- 校验顺序：观测 ID、测量有限性、深度为正、几何已确认且 `allow_pnp`、规则可用性、定义键一致、事务帧一致、种类为 `initialization`。
- 缺 `initial_radius_m` → `invalid_geometry`；缺 `initial_covariance` → `invalid_covariance`；对角元非有限或 ≤ 0 → 拒绝。
- 从 `measurement` 反解世界位置：**`tools::xyz2ypd` 的球坐标逆变换**（因为 `solver.cpp` 写入的是世界系 ypd）。
- `candidate.consumed_observation_ids = {observation.observation_id}`。
- `geometry_catalog_revision` 只取自规则的来源记录，**不拿 `definition_key` 或标定键冒充版本**（见 §3 缺陷 2）。

### 2.7 `Tracker::track_frame` 的 D-2 五选一

实现严格按优先级，并且**每帧最多一次正式提交**：

1. `!eligibility.allow_state_update` → 什么都不做，`kind = none`，不导出新快照。
2. 无先验 + 有合法候选 → `initialization`（调 `commit_initial_estimate`）。
3. 无先验 + 无候选 → 不写入。
4. 有先验 + 预测失败 → `reset`（调 `reset_corrected_estimate`）。
5. 有先验 + 有可接受测量 → `measurement`（调 `commit_associated_frame`，内部恰好一次 `apply_accepted_observations`）。
6. 有先验 + 无可接受测量 → `prediction_only`，**不写账本**。

### 2.8 `Tracker::estimator_snapshot`

- 只读。标定不符 → `calibration_mismatch`；目录中找不到状态绑定的几何 → `geometry_mismatch`。
- 不把请求的新资产覆写到旧状态。

### 2.9 测试（`tests/predictive_roi/implementation/m05/`）

| 测试 | 断言 | 覆盖的验收 ID |
| --- | --- | --- |
| `m05_initialization_provenance` | 35 | `g0_initialization_model_provenance` |
| `m05_association_one_to_one` | 29 | `g2_one_to_one_association`、`g2_same_class_two_vehicles`、`g2_class_geometry_compatibility`、`g2_unknown_candidate_isolation` |
| `m05_innovation_gating` | 58 | `g0_prior_innovation_statistics` |
| `m05_track_frame_transaction` | 34 | `g2_initialization_single_consumption`、`g2_unknown_candidate_isolation`、一帧一次提交 |
| `m05_rejection_no_refresh` | 19 | `g2_rejection_does_not_refresh_age`、`g2_geometry_revision_invalidates_prior` |

端到端测试用**真实 `Solver`** 把选定世界位姿投影成像素，再喂回检测链，使 PnP 恢复同位姿——测的是事务语义，不是"看起来对"的常数。

**负对照实验（5 项，全部有效）**：

| 破坏 | 结果 |
| --- | --- |
| 关闭 `used_models` 唯一性检查 | `m05_association_one_to_one` 失败 2 项 |
| 把 4 维 95% 阈值改成 `0.711` | `m05_innovation_gating` 失败 4 项 |
| 无条件声称 `measurement` 提交 | `m05_rejection_no_refresh` 失败 2 项 |
| 初始化不记录消费 ID | `m05_track_frame_transaction` 失败 ≥5 项 |
| 删除定义键一致性检查 | `m05_initialization_provenance` 失败 2 项 |

---

## 3. 本阶段发现并修复的真实缺陷

1. **`apply_accepted_observations` 没有设置 `source_frame` / `state_time`。**
   后验是 `predicted_prior` 的副本，帧键与时刻仍是上一帧。正式提交时 `validate_commit_candidate` 判为 `frame_mismatch`，表现为"测量永远提交不上"，而表面现象只是 `state_written == false`。已改为写入 `accepted.key` / `accepted.image_time` / `last_accepted_observation_time`。

2. **`make_initial_estimate` 把 `definition_key` 冒充 `geometry_catalog_revision`。**
   原代码在没有目录版本时用几何定义键或标定键填充"目录版本"。这会让一个根本没有版本记录的资产看起来"版本已确认"，并可能在后续比对中错误地放行/拒绝。已改为只从规则的来源记录取版本。

3. **`prediction_only` 不能由 Tracker 直接改账本。**
   M01 只交付了 `commit_initial_estimate` / `commit_associated_frame` / `reset_corrected_estimate` 三个正式提交入口，没有 `prediction_only` 的提交方法。最初实现直接递增 `corrected_ledger_.cursor` 并改 `last_committed_frame`，这等于绕过"账本只由正式提交维护"的约束。已改为**不写账本、不续期观测时间**，只把纯预测结果作为只读输出返回，`state_written = false`。

4. **`resolve_geometry` 被传了位姿而不是像素证据。**
   首次实现把 `select_initial_observation` 返回的 `PoseHypothesis` 交给 `resolve_geometry`（它要 `ImageDetection`）。已改为按 `observation_id` 从批次取回对应检测。

---

## 4. 已实现但**未**验证

| 项目 | 原因 |
| --- | --- |
| `noise` / `transform` 参数 | M07 才产出质量记录与噪声决策；当前 `track_frame` 只做输入占位，**不伪造** `quality_records` / `noise_decisions` |
| `prediction_only` 的正式提交 | 依赖 M00/M01 决定是否新增提交方法；当前实现刻意不写账本 |
| 多装甲同一帧联合更新 | 代码路径存在（`apply_accepted_observations` 支持多条），但端到端测试只跑了单装甲场景 |
| `max_observation_age` | 已传入门控，但没有构造"观测过旧"的端到端用例 |
| 双解判别（ISPPE 镜像） | 只在单元层测了"同观测多解取更优"，未在真实图像上验证 |

---

## 5. 缺资产 / 平台未验证

- **新赛季屏幕物点、倾角、刚体坐标系**：全部测试使用 `synthetic_test_asset`（虚构合成屏）。**不得**据此声称已确认新赛季几何。
- **真实图像 PnP 精度**：无标注数据集，未测。
- **相机-云台外参复标**：沿用 `configs/standard3.yaml` 现值。
- **硬件 P95/P99**：未在任何实车上运行，**不提供任何延迟数字**。
- 根 `CMakeLists.txt` 仍因 `io/CMakeLists.txt:25` 的 `Unsupported architecture: arm64!` 无法整体配置（既有问题，未绕过）。

---

## 6. 复现命令

```bash
SP_VISION_DEP_RUNNER="/Users/angelina/Documents/ChatGPT/RobotMaster/sp_vision_25/dev/dependencies/run.py"

# 配置 + 构建
python3 "$SP_VISION_DEP_RUNNER" cmake -S tests/predictive_roi/implementation/m05 -B build/implementation-m05 -G Ninja
python3 "$SP_VISION_DEP_RUNNER" cmake --build build/implementation-m05 --parallel 2

# 运行
python3 "$SP_VISION_DEP_RUNNER" ctest --test-dir build/implementation-m05 --output-on-failure

# ASan + UBSan
python3 "$SP_VISION_DEP_RUNNER" cmake -S tests/predictive_roi/implementation/m05 \
  -B build/implementation-m05-asan -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" \
  -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined"
python3 "$SP_VISION_DEP_RUNNER" cmake --build build/implementation-m05-asan --parallel 2
python3 "$SP_VISION_DEP_RUNNER" ctest --test-dir build/implementation-m05-asan --output-on-failure
```

实测结果：两套均为 `100% tests passed, 0 tests failed out of 5`。

---

## 7. 给 M06 / M07 的接口事实

- `track_frame` 返回的 `estimate` **一定是提交后的正式快照**（`initialization` / `measurement` 之后重新导出），不是候选后验。
- `prediction_only` 时 `estimate` 是"本帧时刻的预测先验"，`state_written == false`，调用方**不得**据此认为状态已提交，也不得据此刷新目标年龄。
- 帧不合格时 `estimate == nullopt`：ROI 必须走全帧检测，不能拿旧状态当"本帧可用"。
- `estimator_snapshot` 在几何目录版本变化时返回 `geometry_mismatch`，此时**不得**继续用旧先验做预测裁剪。
- `commit.consumed_observation_ids` 是该帧实际消费的观测 ID；初始化帧之后同一 ID **不得**在同帧再次进入 `apply_accepted_observations`。

---

## 8. 留给 M00 决定的事项

1. **是否新增 `prediction_only` 的正式提交方法。** 当前实现不写账本，因此"纯预测帧"不会推进 `state_revision`。如果后续 ROI 需要"每帧都有正式 revision"，需要在 M01 增加提交入口，而不是让 Tracker 直接改账本。
2. **`TargetTransactionProbe` 测试接缝**（M01 提出，仍未决）是否保留在 `interface.patch`。
