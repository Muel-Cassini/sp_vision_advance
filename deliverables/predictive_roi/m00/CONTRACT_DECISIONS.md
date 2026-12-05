# M00 契约决策 v1（CONTRACT_DECISIONS）

- 模块：M00（总集成）
- 冻结基线：`SOURCE_SNAPSHOT.snapshot_id = f334523db462d8f2cebb110e6c5363327e486fb46561e59252295e033993c181`
- 冻结副本：`sp_vision_25/build/predictive_roi/m00-frozen/`（254 文件逐项 SHA256 校验通过，重算 snapshot_id 一致）
- 契约版本：`M00-CONTRACT-v1`（2026-12-02）
- 状态：**bootstrap 产出**。本文只确定接缝与归属，不代表任何算法函数已有函数体。

本文只回答提示词要求 M00 先收口的四件事，外加两处 M00 必须单独裁决的接缝（Aimer/U 隔离、G4 链接隔离）。
凡本文未列出的实现选择，由源码可判定的由模块自行决定，不得回问。

---

## 0. 事实基线（核对后写死，供所有模块引用）

| 事实 | 结论 | 证据 |
| --- | --- | --- |
| 快照完整性 | 254 文件 + 7 参考文档哈希全匹配，`snapshot_id` 可由冻结副本重算复现 | 逐文件 SHA256 校验 |
| 仓库中非文档文件 | 恰好等于快照集合，无遗漏无多余（多出 0 个） | 全树遍历比对 |
| V4 实现体 | 框架目录 `.cpp` 数量为 **0**；30 个头文件仅声明 | `find ... -name '*.cpp'` |
| 现有测试证据 | 54 项：1 项头文件编译 + 53 项 `SKIP:` 占位；实跑 `100% tests passed` 但 53 项为 Skipped | 本次真实执行 ctest |
| 头文件独立编译 | 30 个框架头文件可单独编译通过（`-Wall -Wextra -Werror -pedantic`） | 本次真实构建 exit=0 |
| 声明存在 ≠ 可链接 | `load_*`/`validate_*` 等 7 个符号**仅声明无定义**，链接必然失败 | 全局 grep 只有 3 处声明 |

**关键结论：当前工程"编译得动、链接不动、行为为零"。** 任何模块交来的 `.cpp` 若未接入 `tasks/auto_aim/CMakeLists.txt` 显式清单，都不会被编译——这是 M00 的 `build-integration.patch` 职责。

### 0.1 接口归属修正（文档与源码不一致处，以源码为准）

| 提示词列出 | 实际声明位置 | M00 实现文件 |
| --- | --- | --- |
| `load_runtime_config`、`validate_runtime_config` | `tasks/auto_aim/runtime/frame_processor.hpp:31,53` | `tasks/auto_aim/runtime/configuration.cpp` |
| `load_pipeline_config`、`validate_pipeline_config` | `tasks/auto_aim/roi/pipeline.hpp:47,51` | `tasks/auto_aim/roi/config.cpp` |
| `load_config`、`validate_config`、`validate_sample_config` | `tasks/auto_aim/roi/config.hpp:52,54,57` | `tasks/auto_aim/roi/config.cpp` |

**决策 D-0**：不存在 `runtime/configuration.hpp`，不新建。声明留在 `frame_processor.hpp`，M00 只补定义。
理由：新增公共头会扩大跨模块依赖面；`frame_processor.hpp` 已被 `runtime/` 侧引用，补定义不改任何签名，属零接口变更。

---

## 1. 纯 h/H 方程如何从 Target 私有函数共享

### 现状
`Target` 把运动学方程锁在私有成员里：`h_armor_xyz()`、`h_jacobian()`、`update_ypda()` 均为 `private`，且 `ekf_x()[7]`/`[8]` 这类**裸下标**散落在 `aimer.cpp:41,163,204,205` 与 `target.cpp:132,243,244,272,285`。

### 决策 D-1（共享方式）
**纯方程上移到 `core::` 自由函数，Target 改为薄封装，不复制第二套数值。**

1. **模板参数化，不传整个 Target**：
   `h_armor_xyz(x, id, armor_count)` 与 `h_jacobian(x, id, armor_count)` 的公开形态不接收 `Target*`，只接收 `Eigen::VectorXd` + 标量参数。这样 ROI 预测、Aimer 预测、正式预测可共用同一实现，且不诱导把 Target 可变状态漏给只读路径。
2. **共享边界只到"纯函数"**：`propagate_estimate(source, destination)`（`core/estimate.hpp:73`）是唯一运动原语。`Target::predict` 与 ROI 查询都必须调用它，**禁止**各自实现一份 Q 离散。
3. **Target 保留的私有职责**：`update_ypda` 这类**带状态假设**的更新逻辑留在 Target，因为它绑定 `switch_count_`/`armor_num_` 语义；上移的只有 `h`/`H` 纯几何部分。
4. **具名状态替换裸下标**：`core::KinematicState::yaw_rate_rad_s()`、`radius_m()`、`component(StateComponent)` 是唯一合法读取方式。**新代码禁止写 `x[7]`/`x[8]`**。

### 风险与边界
- 上移 `h_armor_xyz` 会触碰 U 基线（原 `target.cpp` 行为）。M00 要求：先落 `g0_shared_propagation_equivalence` 的 dt=0/正/负用例，**证明上移前后数值逐位一致**，再删原私有实现。不允许"上移 + 顺手改公式"。
- `x[7]` 的语义是 yaw_rate、`x[8]` 是 radius（已由 `StateComponent` 枚举确认）。`aimer.cpp:41` 处 `ekf_x()[7] > decision_speed_` 用的是 yaw_rate，而 `aimer.cpp:163` 的 `abs(ekf_x()[8]) <= 2` 用的是 **radius**——两者语义不同却相邻，属高危误读点。**D-1 要求这两处分别改用具名读取，并各自附独立测试。**

---

## 2. 初始化 / 重置 / 更新在同帧的互斥

### 现状
`core/transaction.hpp:12` 已定义 `CommitKind { none, initialization, prediction_only, measurement, reset }`，但**没有规定同帧如何互斥选择**。

### 决策 D-2（同帧唯一事务）
**每帧恰好一次正式写入，五选一，由 Tracker 在进入提交前一次性决定，之后不得改选。**

选择优先级（**硬顺序，不允许"都试一遍"**）：

| 序 | 条件 | CommitKind |
| --- | --- | --- |
| 1 | 帧资格失败（坏姿态/重复/乱序/超龄） | **不调用 Tracker**，`make_skipped_frame_result` |
| 2 | prior 自身几何/标定/模型不兼容，且无合法新 PnP | `reset` |
| 3 | 无 prior，且存在合法初始化候选 | `initialization` |
| 4 | 有 prior，且关联后存在被接受的测量 | `measurement` |
| 5 | 有 prior，本帧无可用测量但预测先验合法 | `prediction_only` |
| 6 | 其余 | `none`（无写入） |

**互斥的强制规则：**
- `initialization` 与 `measurement` **同帧互斥**：初始化消费的 `consumed_observation_ids` 在该帧**不得**再进入 `apply_accepted_observations`（契约 9）。
- 一次 `commit_associated_frame` 内部**只调用一次** `apply_accepted_observations`；外层先算再提交属重复更新，禁止。
- 多个不同装甲可在**同一次** `measurement` 提交中各自贡献一次——这仍是"一个事务"，不是多次写入。
- `reset` 与 `prediction_only` 互斥：本帧若判定需清理，就不再输出预测先验。
- 帧资格失败时**即使**旧状态仍物理存在，也不得提交任何 kind；控制资格先行阻断（契约 11）。

### 不变式（可测试断言）
对任一 `FrameKey`，`CommitLedger.cursor.last_committed_frame` 被写入后：
- 同帧再次提交必须返回 `CommitFailure::duplicate_frame`；
- `state_revision` 恰好 +1，`target_generation` 仅在 `initialization`/`reset` 时改变；
- `last_accepted_observation_time` 仅在 `initialization`/`measurement` 时前进。

---

## 3. `candidate.state_time` / `source_frame` / `revision` 的变更时机

### 现状
`core/estimate.hpp:50-55` 定义：
```
FrameKey source_frame;      // 最近正式处理帧
TimePoint state_time{}, last_accepted_observation_time{};
uint64_t  target_generation, state_revision;
```
但未规定候选计算阶段哪些字段可变。

### 决策 D-3（三层生命周期，严格单向）

**层 A — 查询/候选（纯计算，零写回）**
`propagate_estimate`、`prepare_frame`、`apply_accepted_observations`、`associate_frame` 产出的一切快照：
- `state_time` = **本帧图像时刻**（预测到本帧，不是未来命中时刻）
- `source_frame` = **保持 prior 的旧值不变**（纯预测不改变来源）
- `state_revision` = **保持旧值不变**
- `target_generation` = 保持旧值
- `last_accepted_observation_time` = **保持旧值**（观测年龄不得因预测变新）

> 例：prior `state_time=1000ms`、`source_frame=帧N`、`last_accepted=984ms`；本帧图像 `1016ms`。
> 查询与正式处理都从原状态预测 16ms；候选的 `state_time=1016ms`，但 `source_frame` 仍是帧N，`last_accepted` 仍是 984ms（年龄 32ms，不是 16ms 或 0）。

**层 B — 正式提交（唯一写入点）**
仅 `Target::commit_*` 内部：
- `state_time` ← 本帧图像时刻
- `source_frame` ← 本帧 `FrameKey`
- `state_revision` ← +1
- `last_accepted_observation_time` ← 本帧时刻（**仅** initialization/measurement）
- `target_generation` ← 新值（**仅** initialization/reset）

**层 C — 查询（ROI/Aimer）**
只读层 B 的快照副本，**不得**回写任何字段，不得调用有副作用的 `convergened()`。

### 强制条款
- `CandidateUpdateResult` **不是** `CommitReceipt`。它的 `applied_observation_ids` 只表示"候选后验用过"，**不续期、不计入正式消费**。
- 禁止"查询结果写回后再预测一次"。同一帧的查询与正式处理**必须**从同一个原状态出发。
- `state_time` 前移但 `source_frame` 不变，是合法且有意义的中间态（"预测到了本帧，但尚未用本帧证据"）；代码不得把二者绑定更新。

---

## 4. 失败不续期的账本规则

### 决策 D-4（续期判定表）

**唯一续期条件：`CommitReceipt.state_written == true` 且 `kind ∈ {initialization, measurement}`。**

| 情形 | `state_written` | 续期 `last_accepted` | 递增 `state_revision` |
| --- | --- | --- | --- |
| 初始化成功（真实观测消费一次） | true | ✅ | ✅ |
| 测量更新成功 | true | ✅ | ✅ |
| 纯预测先验提交 | true | ❌ | ✅ |
| 重置 | true | ❌ | ✅ |
| 关联成功但无被接受测量 | false | ❌ | ❌ |
| PnP 拒绝 / NIS 拒绝 / 重投影拒绝 | false | ❌ | ❌ |
| 数值失败（非有限/负深度/协方差非正定） | false | ❌ | ❌ |
| 重复帧 / 旧 revision / 错代次 / 错资产 | false | ❌ | ❌ |
| 帧资格失败（未调 Tracker） | false | ❌ | ❌ |
| 空观测（正常漏检） | 视 kind | 仅 prediction_only 不续期 | 视 kind |

**"不部分写回"的强制实现要求：**
`commit_*` 必须先完成**全部**校验与数值计算（构造完整候选 x/P/模型/时刻/账本），**全部成功后才一次性赋值**。任一失败路径必须保证 `ekf_.x`、`ekf_.P`、`corrected_model_`、`t_`、`corrected_ledger_` **五者全部不变**。

**测试断言（可机械验证）：**
对每个失败原因，提交前后快照 `{x, P, state_time, source_frame, revision, generation, last_accepted}` 逐字段相等。此项由 `g2_rejection_does_not_refresh_age`、`g2_duplicate_commit_rejected`、`g2_stale_transaction_rejected`、`g2_atomic_commit_single_prediction` 覆盖。

---

## 5. M00 专项裁决 A：Aimer 修复对 U 的影响

### 现状（已核实）
`aimer.cpp` 两处高危：
- `:41` `target.ekf_x()[7] > decision_speed_ ? ...` — 用 **yaw_rate** 判高速，但**未取绝对值**，负高速走错分支。
- `:163` `std::abs(target.ekf_x()[8]) <= 2` — 用的是 **radius**（`[8]`），不是 yaw_rate。

新增声明 `RotationRegime evaluate_rotation_regime(state, decision_speed_rad_s)`（`aimer.hpp:27`）已就位。

### 决策 D-5
1. **C 路径**改用 `evaluate_rotation_regime`：`high_speed` 用 `|yaw_rate|` 判定，方向符号独立保留在 `signed_yaw_rate_rad_s`。
2. **U 路径必须逐位保持不变**。由于 U 依赖 `aimer.cpp` 这个**公共原函数**，而 M00 有权改它，故：
   - **不采用**"改公共函数 + 声称 U 不变"；
   - **采用**：`aimer.cpp` 内保留原逻辑为**显式 U 分支**（`ExecutionProfile::upstream_reference`），C 分支走新函数；
   - 并在 M00 bootstrap 阶段**保存一份原始 `aimer.cpp` 的可复现参考**（`deliverables/predictive_roi/m00/reference/aimer_upstream_reference.cpp.txt`），供 `g3_baseline_profile_regression` 的 U 分支做独立比对。
3. `evaluate_rotation_regime` 必须有独立测试：正负等幅角速度 → `high_speed` 同值、符号相反；改半径 → 不改变高速判定。

> 本轮 bootstrap **不改** `aimer.cpp`（属 M06 自有实现文件）。本文只锁定接缝语义与 U 参考的保存义务。M06 交付时必须满足 D-5。

---

## 6. M00 专项裁决 B：G4 未构建时的链接隔离

### 决策 D-6
1. **构建能力边界**：G4（`resolution`/`uncertainty`/`localizer`/`async_binding`）默认**不编译**。核心目标不得引用其符号。
2. **PImpl 隔离**：任何持有 G4 可选组件的类，析构/构造必须在 `.cpp` 中定义（`= default` 也放 `.cpp`），避免未定义符号。`FrameProcessor` 已是 `struct State; unique_ptr<State> state_;` 形态——**符合要求，保持**。
3. **请求即拒绝**：若配置 `resolution.enabled=true` 但构建未包含该能力，`validate_*_config` **必须返回明确 `ConfigIssue` 并使启动失败**。**禁止**提供"恒成功/空结果"的假算法函数来保链接。
4. 实现手段用**编译期能力表**（如 `constexpr bool kHasG4Resolution = false;` 由 CMake 定义注入），而非运行期猜。

---

## 7. 配置层：合法性 vs 本帧资格（两件事必须分开）

### 决策 D-7
| 层 | 由谁判 | 失败后果 |
| --- | --- | --- |
| **配置合法性**（启动时一次） | `validate_config` / `validate_pipeline_config` / `validate_runtime_config` | 启动**失败**，明确报错，不降级 |
| **本帧域资格**（逐帧） | `FrameEligibility` + `GeometryReadiness` | 本帧**降级**（全图/仅检测/跳过），不阻断进程 |

**必须实现的硬拒绝（启动期）：**
- `profile == upstream_reference && roi.enabled == true` → **拒绝启动**（契约 12，`g3_baseline_profile_regression` 负例）。
- `roi.enabled == true` 但 `BackendCapabilities.network_size != 640×640` 或 `contextual_crop_supported == false` → **拒绝启动**，不静默退回全图。
- G4 请求启用但编译未包含 → 拒绝启动（D-6）。

**必须实现的逐帧降级（不阻断）：**
- 几何未确认 → `allow_pnp=false`，但 `allow_detection=true`（契约 2）。
- 缺 ROI 支撑点但 PnP 几何合法 → 全图检测，PnP/关联/提交照常（`g3_missing_support_pnp_continues`）。
- 姿态缺失 → `allow_detection=true`，`allow_state_update=false`，`allow_predictive_crop=false`（契约 4）。

**配置解析硬要求（D-7b）：**
- 所有 `std::optional<T>` 字段：`roi.enabled=true` 时缺失即**报错**，不得用默认值激活。
- 重复键、越界值、非法资产映射、存储上限未设 → 报 `ConfigIssue`。
- `GeometryEvidence::unconfirmed` **不得**被解析升级为 `confirmed`。

---

## 8. 角点证据写回接缝（要求 5 的裁决）

### 现状
`YOLO::detect` 返回 `std::list<Armor>`；`build_observation_batch` 输入 `const std::list<Armor>& filtered_armors` + `const ImageDetections& evidence`，**按 `observation_id` 连接**。但 `detect` 是 `const ImageDetections` 之外的路径，修正后的最终角点如何从检测阶段回到 `ImageDetections` 尚未定义。

### 决策 D-8
1. **唯一通道**：`ObservationId`（`Armor::observation_id` 已是 `std::optional<std::uint64_t>`）。角点修正的最终结果写入 `ImageDetection::physical_points` / `detector_corners_original` / `geometry.corners`，由 `detect_frame` → `finish_frame_armors` 一步完成。
2. **禁止 `const_cast`**：`ImageDetections` 在检测阶段应**按值产出**（非 `const` 引用输入）。若现有签名是 `const ImageDetections&`，则修正必须在**构造该对象之前**完成，或改为返回新对象。
3. **禁止日志留旧点**：`detector_corners_original` 保留修正前点，`geometry.corners` 存修正后点；两者同时存在且**语义明确**，日志只记录实际用于 PnP 的那一组。
4. **一致性校验**：`build_observation_batch` 必须拒绝 `id` 重复、`id` 不在 evidence 中、点序非凸/退化的条目的（已声明于 `association.hpp` 注释）。

> 本轮 bootstrap 不改任何实现文件。D-8 是 M03/M05 交付时必须满足的接缝约束。

---

## 9. 交付与集成顺序（M00 收口）

### M00 自身实现顺序
1. **bootstrap**（本轮）：冻结副本 ✅、契约 v1（本文）✅、所有权/依赖版本表、可运行离线测试入口。
2. **配置与门控**：`runtime/configuration.cpp` + `roi/config.cpp` 的 7 个函数；启动拒绝负例。
3. **离线核心**：真实可链接的 core 目标，切开 CAN/相机/ROS2；G4 隔离；`build-integration.patch`。
4. **接单集成**：逐模块核 base hash → dry-run → 应用 → 回归。
5. **闭环**：C 全图 → R 固定 ROI → 可选 G4；Skipped 逐项替换。

### 模块交付验收门槛（M00 拒收条件）
- `change_manifest.json` 的 `base_snapshot_id` 必须是 `f334523d…c181`，`before_sha256` 与实际冻结文件一致；
- 共享文件改动必须单列 `interface.patch`，不得混入模块源码补丁；
- 新增 `.cpp` 必须附 `build-integration.patch`，否则不编译；
- 测试必须**真实运行**并给退出码，不得把 Skipped 改成 `echo PASS`；
- **禁止**恒成功/全零位姿/空检测/无条件放行的生产占位实现。

### 主责验收 `g3_baseline_profile_regression` 的分解
| 分支 | 何时可验 | 依赖 |
| --- | --- | --- |
| `U+ROI=true` 启动拒绝 | **阶段 2 即可验**（纯配置） | 仅 M00 |
| 非支持后端不静默降级 | **阶段 2 即可验**（纯配置） | 仅 M00 |
| U 保持原路径 | 阶段 5 | M10 原 R + 原始参考 |
| C 全图 ROI=false | 阶段 5 | M01–M06 |
| R↔C 只变视图 | 阶段 5 | M06 |

> 即：该 ID 的**负例部分**不依赖任何算法模块，M00 在阶段 2 就可给出真实测试与退出码；正例部分须等 C/R 闭环。**不得**因正例未就绪而把整个 ID 留作 Skipped。

---

## 10. 本版本明确未决 / 待资产项

| 项 | 状态 | 处置 |
| --- | --- | --- |
| 新屏结构/物点/尺寸/安装/刷新 | **缺资产** | 门控 + 默认回退，不猜常量 |
| `NoiseCalibrationAsset` 数值模型 payload | **缺资产** | 校准 R 默认关闭，仅记录质量 |
| 姿态 6 维误差的坐标/扰动顺序 | **缺定义** | `ProjectionErrorBudget` 缺项保持空，不填零 |
| 档位/局部模型实际解码映射 | **缺资产** | G4 默认关闭，请求即拒绝 |
| Linux SocketCAN / 厂商 ELF SDK / ROS2 | **平台未验证**（macOS ARM） | 如实标注，不伪造平台头 |
| `runtime/configuration.hpp` | **不存在** | 决策 D-0：不新建，定义放 `configuration.cpp` |

---

**契约版本 `M00-CONTRACT-v1` 生效。** 各模块在 `f334523d…c181` 基线上叠加批准补丁后实施；需要变更公共接缝时提交 `interface.patch` 并说明理由，由 M00 发下一版契约。
