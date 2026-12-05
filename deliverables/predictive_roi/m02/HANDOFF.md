# M02 交付说明：时间映射、最新帧与非消费式 IMU 历史

> 契约依据：`M00-CONTRACT-v1`（`deliverables/predictive_roi/m00/CONTRACT_DECISIONS.md`）
> 基线：`snapshot_id = f334523db462d8f2cebb110e6c5363327e486fb46561e59252295e033993c181`
> 所有"通过"均附真实命令与退出码；未执行项明确写"未执行"。

## 实现范围

| 接口 | 文件 | 状态 |
| --- | --- | --- |
| `LatestFrameMailbox` | `io/frame_delivery.cpp`（新建） | 已实现且已测 |
| `ImuHistory` | `io/pose_history.cpp`（新建） | 已实现且已测 |
| `interpolate_pose`（新增纯原语） | `io/pose_history.cpp` | 已实现且已测 |
| `make_frame_timing` | `tasks/auto_aim/core/time_alignment.cpp`（新建） | 已实现且已测 |
| `make_imu_query` | 同上 | 已实现且已测 |
| `make_aligned_pose` | 同上 | 已实现且已测 |
| `make_frame_context` | 同上 | 已实现且已测 |
| `evaluate_frame` | 同上 | 已实现且已测 |
| `CBoard::imu_at_with_metadata` | `io/cboard.cpp` | **已实现，平台未验证** |

## 时间映射的核心语义

按提示词 3 的映射链：

```
camera_rx = 100ms, dc = 8ms, di = 3ms
  image = camera_rx - dc          =  92ms
  query = image + di               =  95ms
```

测试用**手算值** 92/95 断言，不由被测实现生成。已验证：

- `dc > 0` 使 `image_time` 早于 `host_receive_time`；
- `di > 0` 使 query 落在 `image` 与 `camera_rx` 之间（95 ∈ (92, 100)）；
- 已标记 `exposure_aligned` 的时间戳**不再减 dc**（防重复扣减）；
- 无证据时 `meaning` 保持 `unknown`，原始时间戳不被猜测性调整。

## 质量分级：插值成功 ≠ verified

提示词 4 明确要求"插值成功不自动升级 verified"。实现按证据分级：

| 条件 | PoseQuality |
| --- | --- |
| 未包围 / 四元数非法 / nullptr | `unavailable` |
| 包围成功，无误差界 | `legacy_unverified` |
| 有误差界，无标定证据键 | `bounded` |
| 有误差界 **且** 有标定证据键 | `verified` |

## 资格判定：三条独立通路

`evaluate_frame` 分别给出 `allow_detection` / `allow_state_update` / `allow_predictive_crop`。

**最关键的一条**：缺姿态时 `allow_detection = true` 但 `allow_state_update = false`。
这正是契约"缺姿态可检测但不授予测量更新/裁剪资格"的实现。

检测资格只与帧本身有关（空图、重复、乱序、流重启、处理超龄、时钟映射缺失），
**几何完全不参与**——这一条我单独立了测试。

## 真实命令与退出码

```bash
SP_VISION_DEP_RUNNER="/Users/angelina/Documents/ChatGPT/RobotMaster/sp_vision_25/dev/dependencies/run.py"
python3 "$SP_VISION_DEP_RUNNER" cmake -S tests/predictive_roi/implementation/m02 -B build/implementation-m02 -G Ninja
python3 "$SP_VISION_DEP_RUNNER" cmake --build build/implementation-m02 --parallel 2
python3 "$SP_VISION_DEP_RUNNER" ctest --test-dir build/implementation-m02 --output-on-failure
```

| 配置 | 退出码 | 结果 |
| --- | --- | --- |
| configure | 0 | — |
| build | 0 | — |
| ctest（Release） | 0 | 4/4 通过 |
| ASan + UBSan | 0 | 4/4 通过，无报告 |
| **TSan** | 0 | 4/4 通过，无数据竞争 |

### 断言明细（140 项）

| 测试 | 断言 | 主责验收 ID |
| --- | --- | --- |
| `m02_frame_delivery` | 18 | `g1_latest_frame_delivery` |
| `m02_pose_history` | 58 | `g1_imu_history_bounded_query` |
| `m02_time_mapping` | 28 | `g1_time_mapping_signs` |
| `m02_eligibility` | 36 | `g1_eligibility_epoch_and_age` |

## 验收 ID 结果

| 验收 ID | 状态 | 依据 |
| --- | --- | --- |
| `g1_latest_frame_delivery` | **已实现且已测** | 连发 1/2/3 → 取到 3；`replaced_unprocessed==2`；发布方析构后图像仍可读；截止时间生效；析构唤醒等待者 |
| `g1_imu_history_bounded_query` | **已实现且已测** | 重复查询结果一致且历史不缩水；重复/乱序/非法四元数拒绝；容量与时长双重上限；无包围不伪造 |
| `g1_time_mapping_signs` | **已实现且已测** | 100/8/3ms → 92/95ms（手算）；符号方向；已映射不重复减 dc；无证据不升格 |
| `g1_eligibility_epoch_and_age` | **已实现且已测** | 缺姿态→可检测不可更新；重复/乱序/超龄；流重启不混旧结果；标定变化拒绝更新 |

## 我在这一轮改出的三个真实缺陷

### 1. `LatestFrameMailbox` 析构 use-after-free（段错误）

最初实现只置 `closed` 后立即销毁 `state_`，被唤醒的等待线程返回途中访问已释放内存 → **segfault**。

修法：加 `active_waiters` 计数 + `shutdown_complete` 条件变量，
析构**等所有在途 `take_until` 退出**后才释放。

负例验证：去掉等待逻辑后 `exit=139`，恢复后通过。

### 2. `bracket_until` 把"永久不可能"误报为 `timeout`

"查询早于全部样本"是不可能再满足的（样本按时间升序追加），
但实现会空等到截止再报 `timeout`，语义错误且浪费 30ms。

修法：引入三态 `satisfied / impossible / pending`，`impossible` 立即返回 `no_bracket`。

### 3. 测试的数据传递存在真实数据竞争（TSan 发现）

`m02_frame_delivery` 测试 7 里，消费者线程读取 `unique_ptr<LatestFrameMailbox>`，
主线程同时 `reset()`——**TSan 报 `unique_ptr.h` data race**。

这是**测试代码**的问题，不是被测代码。修法：主线程独占 `unique_ptr`，线程只拿裸指针。

我要强调：如果没有跑 TSan，这个缺陷会一直潜伏。

## 一个补测出来的覆盖缺口

负例测试"让查询消费样本"时，**最初 0 项失败**——说明我的非消费断言太弱：
只比对了重复查询的返回值，而消费首个样本后中部查询仍能成功。

补强后：先记录一个早期时刻可包围，反复查询后再查**同一早期时刻**，
若历史被消费则必然失败。现在该负例触发 4 项失败。

## 平台未验证项（如实报告）

### `CBoard::imu_at_with_metadata`

**已实现但无法在本机编译验证**：`io/cboard.cpp` 依赖 `<linux/can.h>`（SocketCAN），
macOS 上编译即失败：

```
io/socketcan.hpp:4:10: fatal error: 'linux/can.h' file not found
```

我曾尝试用临时桩头做语法检查，但桩会覆盖系统 `unistd.h` 导致无关错误，
**该做法不可靠，已放弃并删除桩文件**（未进入任何交付物）。

**实现的实际限制，必须说明**：

`ThreadSafeQueue` 没有 `peek` 或带期限的变体，CAN 回调线程是唯一 push 方。
在不修改 `ThreadSafeQueue`（公共基础设施，非本模块权限）的前提下，
`imu_at_with_metadata` **无法做到"零消费 + 主动等待新样本"**。

当前实现：基于 `data_ahead_`/`data_behind_` 判断包围，未包围即按截止时间返回失败，
**不推进任何游标**（保证不破坏原 `imu_at` 语义），也**绝不伪装成功**。

插值本身复用了 `interpolate_pose`——与离线测试**同一份代码**，该部分已被充分测试。

Linux 真机验证前，"有限等待"分支视为未完成。

### 既有 `CBoard::imu_at` 的重复时间除零风险

原实现 `t_ab = t_b - t_a` 后直接 `t_ac / t_ab`；若两样本时间戳相同会除零。
我**没有修改** `imu_at`（U 路径，契约 12 要求不得伪称 U 不变）。
新增的 `interpolate_pose` 已显式拒绝零长度区间，corrected 路径不受此影响。

## interface.patch（给 M00 审查）

**改动：把纯数据结构 `ImuAlignment` 从 `cboard.hpp` 移到新头 `io/imu_alignment.hpp`。**

**必要性**：`time_alignment.hpp` 原本只前置声明 `io::ImuAlignment` 以避免依赖 `cboard.hpp`，
但 `make_aligned_pose` 必须看到结构定义才能实现。
而 `cboard.hpp → socketcan.hpp → <linux/can.h>`，使该函数在任何非 Linux 主机上**无法编译和测试**。

这与 M00 处理 `ShootMode` 是同一模式：把与硬件无关的纯数据从硬件头中切出。

**行为不变**：`cboard.hpp` 包含 `io/imu_alignment.hpp`，所有既有使用者仍可见 `ImuAlignment`。

**影响面**：`cboard.hpp` 使用者零改动；`io/cboard.cpp` 仍只在 Linux 上构建。

## 集成顺序

1. M00 审查并应用 `patches/interface.patch`（2 个头文件）。
2. 应用 `patches/build-integration.patch`（`auto_aim` 目标 +1 源）与
   `patches/io-build-integration.patch`（`io` 目标 +2 源）。
   > 注意：`build-integration.patch` 以 **M00+M01 已应用**为前提。
3. 本模块测试可独立运行，不依赖上述任何补丁。
4. 待有 Linux 目标机后，验证 `CBoard::imu_at_with_metadata` 并更新本报告。

## 明确未实现 / 受限项

| 项 | 状态 | 原因 |
| --- | --- | --- |
| `CBoard::imu_at_with_metadata` 的主动等待 | **平台未验证** | 需 Linux + 真实 CAN；且 `ThreadSafeQueue` 无 peek |
| 与相机 SDK 的真实时间戳对接 | **缺资产** | 无相机硬件/GigE 时间戳能力 |
| `dc`/`di` 的真实数值 | **缺资产** | 需 Linux 真机采集（见下节） |
| 与 M09 回放的联调 | **依赖未就绪** | M09 未交付 |

## 需要的数据与最小获取方式

| 数据 | 用途 | 最小获取方式 |
| --- | --- | --- |
| `camera_receive_minus_exposure` (dc) | 图像时间映射 | 用高帧率秒表/闪光同步，记录 SDK 返回时刻与曝光时刻之差，取多次中位数 |
| `imu_receive_minus_sample` (di) | IMU 查询映射 | STM32 侧在采样时刻翻转一个 GPIO，主机记录 CAN 到达时刻，两者之差 |
| 两者各自的不确定度 | 误差界 | 上述测量的标准差；无测量时保持空值（本实现会如实降级） |

**在拿到这些数值前，`TimingCalibration` 的对应字段必须保持空**，
本实现会返回 `unknown` / `legacy_unverified` 并拒绝严格策略下的更新——
这是正确行为，不是缺陷。
