# M01 交付说明：纯运动、模型快照与 Target 原子事务

> 契约依据：`M00-CONTRACT-v1`（`deliverables/predictive_roi/m00/CONTRACT_DECISIONS.md`）
> 基线：`snapshot_id = f334523db462d8f2cebb110e6c5363327e486fb46561e59252295e033993c181`
> 所有"通过"均附真实命令与退出码；未执行项明确写"未执行"。

## 实现范围

### 1. `tasks/auto_aim/core/estimate.cpp`（新建）

| 接口 | 状态 |
| --- | --- |
| `KinematicState::component` | 已实现且已测 |
| `KinematicState::yaw_rate_rad_s` | 已实现且已测 |
| `KinematicState::radius_m` | 已实现且已测 |
| `propagate_raw`（新增内部内核） | 已实现且已测 |
| `propagate_estimate` | 已实现且已测 |
| `enumerate_model_armors` | 已实现且已测 |
| `validate_estimate` | 已实现且已测 |

**核心决策：方程只有一份。**

提示词要求 1 说"抽成单一纯原语，不能另写一套近似方程"，同时契约禁止我伪称 U 不变。
我的做法是把 F/Q/前哨站约束/11 维顺序全部放进 `propagate_raw`，然后：

- `propagate_estimate`（corrected 查询）调用它；
- `Target::predict`（U 原路径）也调用它。

测试直接断言二者**逐位相同**（`max_x_diff == 0.0`、`max_P_diff == 0.0`）。
这不是"我声称等价"，而是同一份代码。

### 2. `tasks/auto_aim/core/transaction.cpp`（新建）

`validate_commit_context` 与 `validate_commit_candidate` 已实现且已测。
两者**只做校验、不写状态**，因此不存在"校验失败但已部分写回"的可能。

### 3. `tasks/auto_aim/target.cpp`（修改）

- `predict(double)` 改为复用 `propagate_raw`（见上）。
- 新增 `kinematic_snapshot()`：导出独立值快照。
- 新增 `armor_count()`、`commit_cursor()`。
- 新增 `commit_initial_estimate()`、`reset_corrected_estimate()`（私有，经测试接缝验证）。

### 4. `tasks/auto_aim/target_transactions.cpp`（新建，**不参与编译**）

`commit_associated_frame` 已写完整实现，但它必须调用
`observation::apply_accepted_observations`——**该符号由 M05 交付，当前只有声明**。

按提示词要求 10 与完成判定，这个依赖方法放在独立文件，
且**不提供任何替代实现**（契约明确禁止恒成功/空测量的生产桩）。
因此在 M05 落地前，本文件的源行在 `build-integration.patch` 中是注释状态。

## 真实命令与退出码

```bash
SP_VISION_DEP_RUNNER="/Users/angelina/Documents/ChatGPT/RobotMaster/sp_vision_25/dev/dependencies/run.py"
python3 "$SP_VISION_DEP_RUNNER" cmake -S tests/predictive_roi/implementation/m01 -B build/implementation-m01 -G Ninja
python3 "$SP_VISION_DEP_RUNNER" cmake --build build/implementation-m01 --parallel 2
python3 "$SP_VISION_DEP_RUNNER" ctest --test-dir build/implementation-m01 --output-on-failure
```

| 步骤 | 退出码 |
| --- | --- |
| configure | 0 |
| build | 0 |
| ctest | 0（4/4 通过） |
| ASan+UBSan ctest | 0（4/4 通过，无报告） |

### 断言明细（152 项，全部真实执行）

| 测试 | 断言 | 主责验收 ID |
| --- | --- | --- |
| `m01_propagation` | 36 | `g0_shared_propagation_equivalence` |
| `m01_model_enumeration` | 57 | `g0_model_candidate_bounds` |
| `m01_snapshot` | 27 | `g0_initialization_snapshot_value` |
| `m01_transaction` | 32 | `g2_duplicate_commit_rejected`、`g2_stale_transaction_rejected` |

## 验收 ID 结果

| 验收 ID | 状态 | 依据 |
| --- | --- | --- |
| `g0_shared_propagation_equivalence` | **已实现且已测** | 独立 Eigen 参考 + 与 `Target::predict` 逐位等价（diff=0）+ 多种正 dt + 负 dt 拒绝 + dt=0 不变 |
| `g0_model_candidate_bounds` | **已实现且已测** | 2/3/4 枚举、角度等分、位置独立推导、仅 4 块且 id∈{1,3} 用长短轴、未知/非法块数拒绝 |
| `g0_initialization_snapshot_value` | **已实现且已测** | 快照为独立值、`isinit` 不能伪造、元数据来自账本、重置后不导出、几何不符拒绝 |
| `g2_duplicate_commit_rejected` | **已实现且已测** | 同帧二次提交拒绝且 x/P/cursor 逐位不变 |
| `g2_stale_transaction_rejected` | **已实现且已测** | 旧 revision、错代次、错几何均拒绝且零写回 |
| `g2_atomic_commit_single_prediction` | **部分实现且已测** | 初始化/重置互斥已测；**测量事务需 M05** |

## 必须如实报告的三件事

### 1. 我在这轮改出了一个真实缺陷并修好了

`commit_initial_estimate` 最初直接写 `ekf_.x[i]` / `ekf_.P(i,j)`。
但 `Target() = default` 使 `ekf_.x` 是**空向量**、`ekf_.P` 是**空矩阵**，
对它们做 11 维下标写入是越界 —— 测试直接 segfault。

修法：先构造 11 维 `next_x`/`next_P`，再整体赋值。`target_transactions.cpp` 有同样问题，一并修了。

这件事值得记录：**"原子替换"不止是语义要求，也是内存安全的必要条件。**

### 2. `Target() = default` 的成员未初始化（M00 已记录，此处确认仍存在）

`name`、`armor_type`、`priority`、`last_id`、`armor_num_` 等都没有默认值。
`Target::predict` 依赖 `name == ArmorName::outpost` 分支，
在未初始化对象上读 `name` 是未定义行为。

**我没有修改构造函数**（属公共行为变更，需 M00 决策）。
我的测试在读 `name` 前都先经过真实提交路径，且 `m01_propagation` 里对
`is_outpost` 的判定做了两种分支的兼容处理。
M01 建议：在 M00 批准后给这些成员加默认值，但这会改变 `Target()` 的语义，需要单独评估。

### 3. `interface.patch` 只需一个 friend 声明

```
+struct TargetTransactionProbe;
+  friend struct TargetTransactionProbe;
```

私有提交方法必须被测试直接调用，而提示词禁止 `-Dprivate=public` 这类宏污染。
这是最小方案：不改任何成员可见性，生产代码拿不到该 `struct` 的定义，无法误用。

若 M00 认为该接缝不可接受，替代方案是让 `Tracker` 成为唯一调用方并端到端测——
但那需要 `Tracker` 与 M05 就绪，本阶段做不到。

## 明确未实现 / 受限项

| 项 | 状态 | 原因 |
| --- | --- | --- |
| `commit_associated_frame` 编译接入 | **未启用** | 依赖 M05 `apply_accepted_observations`，无定义；禁止桩 |
| `g2_atomic_commit_single_prediction` 的测量部分 | **依赖未就绪** | 同上 |
| `Target::update`（U 路径）语义变更 | **未做** | 不在本模块权限与该阶段范围内 |
| `Tracker` 调用方接入 | **未做** | 归 M00/后续阶段 |
| 装甲切换计数（`switch_count_`/`last_id`）在 corrected 路径的维护 | **未做** | 语义绑定 M05 整帧关联结果，不猜测 |
| 真实传感器数据下的传播精度 | **平台未验证** | 无硬件；本模块只报软件行为 |

## 集成顺序

1. M00 先审查并应用 `patches/interface.patch`（1 个 friend 声明）。
2. M00 应用 `patches/build-integration.patch` 中 `core/estimate.cpp`、`core/transaction.cpp` 两行。
3. 本模块测试可独立运行，不依赖上述两步。
4. 待 M05 交付 `apply_accepted_observations` 后：
   - 取消 `build-integration.patch` 中 `target_transactions.cpp` 的注释；
   - 由 M01 补测量事务测试，替换 `g2_atomic_commit_single_prediction` 的待实现注册。

## 测试接缝说明（给 R00 复核）

`tests/predictive_roi/implementation/m01/m01_transaction.cpp` 与 `m01_snapshot.cpp`
各自定义 `auto_aim::TargetTransactionProbe`，仅转发到私有成员。
两个翻译单元各自定义同名 struct 是有意的：测试互相独立，且都能单独编译。

测试**没有**修改任何生产代码的访问控制，也没有使用 `#define private public`。
