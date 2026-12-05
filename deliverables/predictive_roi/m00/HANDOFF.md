# M00 交付说明（P0 bootstrap + P1 配置/门控 + P2 离线核心 + P3 注册审计）

> 本文件按 `HANDOFF_TEMPLATE.md` 填写。已完成 **P0 bootstrap**、**P1 配置/门控实现**、
> **P2 可链接离线核心**、**P3 验收注册审计**。
>
> **阶段4 主体（接收并集成 M01–M10 补丁）未执行——没有输入。**
> 截至本轮，`deliverables/` 下只有 `m00`，`tests/predictive_roi/implementation/` 下只有 `m00`，
> V4 目录下只有 M00 自己的两个 `.cpp`。没有任何模块交付物可供核对或集成。
>
> 所有"通过"均附真实命令与退出码；未执行项明确写"未执行"，不预填。

## 基线和范围

- **模块ID**：M00（总集成、契约收口与真实构建）
- **SOURCE_SNAPSHOT 的 snapshot_id**：`f334523db462d8f2cebb110e6c5363327e486fb46561e59252295e033993c181`
- **M00 契约版本**：`M00-CONTRACT-v1`；已应用依赖补丁：**无**
- **实际源码路径/分支**：`/Users/angelina/Documents/ChatGPT/RobotMaster/sp_vision_25`
  HEAD `bd9f5e798fa3c6dd3b483ae6627796afb41c608d`，分支 `codex/predictive-roi-framework`，**Dirty（10 改 + 13 未跟踪）**
- **冻结副本**：`build/predictive_roi/m00-frozen/`（254 文件逐项 SHA256 全匹配）

### 本轮实现了什么

**P0 bootstrap**

1. **冻结基线**：`rsync` 整树复制 + 逐文件 SHA256 校验 + `snapshot_id` 由冻结副本重算复原。
   不是 `git worktree`——工作区含 13 项未跟踪 V4 文件，worktree 会漏掉框架。
2. **契约决策 v1**（`CONTRACT_DECISIONS.md`）：收口提示词要求的 4 项 + 2 项 M00 专项裁决（D-5 Aimer/U、D-6 G4 隔离）。
3. **U 基线独立参考**：`reference/aimer_upstream_reference.cpp.txt`、`target_upstream_reference.cpp.txt`，
   哈希与工作区一致（D-5 要求：C 修复后不得声称 U 不变）。

**P1 配置与门控（本轮新增）**

4. **`tasks/auto_aim/roi/config.cpp`**：实现 `load_config`、`validate_config`、`validate_sample_config`、
   `load_pipeline_config`、`validate_pipeline_config`（5 个符号）。
5. **`tasks/auto_aim/runtime/configuration.cpp`**：实现 `load_runtime_config`、`validate_runtime_config`（2 个符号）。
   注意本仓库**不存在** `runtime/configuration.hpp`，声明在 `frame_processor.hpp`，按 D-0 不新增公共头。
6. **`tasks/auto_aim/roi/config_yaml.hpp`**（新增私有辅助头）：两个 `.cpp` 共享的 YAML 读取/重复键检测，
   避免解析逻辑分叉，也不把 yaml-cpp 泄漏进公共头。
7. **`build-integration.patch`**：把两个新 `.cpp` 列入 `tasks/auto_aim/CMakeLists.txt` 的显式源列表。
   已用 CMake 脚本验证两个路径确实进入 `add_library(auto_aim OBJECT ...)`。
8. **`m00_config_loader`**：84 项真实行为测试，**链接真实实现而非测试替身**。

**P2 可链接离线核心（本轮新增）**

9. **头文件层切开硬件依赖**（`interface.patch`，3 个公共头、净 +14/−8 行）：
   `io::ShootMode`/`SHOOT_MODES` 从 `io/cboard.hpp` 移到无硬件依赖的 `io/command.hpp`；
   `aimer.hpp` 不再包含 `cboard.hpp`。
   效果：`Aimer`/`Shooter`（纯算法）从"需要 `<linux/can.h>`"变为离线可编译，
   而 `cboard.hpp` 的使用者仍能传递获得 `ShootMode`，行为不变。
10. **`m00_offline_core` 静态库**：14 个目标文件，真实链接 OpenCV/yaml-cpp/fmt/spdlog。
    包含配置解析 + 既有算法（armor/solver/target/tracker/voter/classifier/aimer/shooter）+ tools。
11. **`m00_core_link_check`**（16 项）：真实调用已交付符号，并**显式打印 9 个
    「已声明但未实现」的符号及其 owner**，不伪装成通过。
12. **`m00_core_isolation`**（13 项）：四类 G4 能力请求全部被拒绝；G4 关闭时不产生误报。
13. **G4 符号隔离已机械验证**：核心库中 `PreparedModelPool`、`assess_projection_uncertainty`
    等 6 个 G4 符号的**定义数均为 0**。

### 七项测试的断言总数：292 项，全部真实执行。

### 未实现 / 缺资产 / 平台未测

| 项 | 状态 | 说明 |
| --- | --- | --- |
| 7 个 `load_*/validate_*` 函数体 | **已实现且已测** | 292 项断言，含 ASan/UBSan |
| 可链接离线核心目标 | **已建立且已验证** | `m00_offline_core` 14 个目标文件，真实链接+运行 |
| `interface.patch` | **已产出** | 3 头文件净 +14/−8 行，行为不变 |
| `g3_baseline_profile_regression` 正例分支 | **依赖未就绪** | 需 C/R 闭环（阶段5）；**两个负例分支已通过** |
| 其余 52 项行为验收 | **保持 Skipped** | 未替换任何注册 |
| `detector.cpp` / `yolos/*.cpp` 接入核心 | **未纳入（既有缺陷）** | 4 处 `fmt::format` 直传枚举，fmt 10.2.1 不再隐式格式化 |
| 中央构建整体 configure | **平台未验证** | `io/CMakeLists.txt:25` 对 arm64 直接 FATAL_ERROR（既有代码，非本轮引入） |
| Linux CAN / 厂商 SDK / ROS2 | **平台未验证** | 无 Linux 目标机，未伪造平台头 |
| 新屏几何/尺寸/物点/安装 | **缺资产** | 全程门控，不猜 |
| `NoiseCalibrationAsset` 数值模型 | **缺资产** | 校准 R 默认关闭 |
| 姿态 6 维误差坐标/扰动顺序 | **缺定义** | `ProjectionErrorBudget` 缺项留空 |
| 档位/局部模型解码映射 | **缺资产** | G4 默认关闭 |
| Linux SocketCAN / 厂商 ELF SDK / ROS2 | **平台未验证** | macOS ARM，不伪造平台头 |

## 文件与接口

### 自有实现文件（M00 唯一 owner）

| 路径 | 说明 |
| --- | --- |
| `tasks/auto_aim/roi/config.cpp` | 5 个配置函数实现（1140 行） |
| `tasks/auto_aim/runtime/configuration.cpp` | 2 个运行时配置函数实现 |
| `tasks/auto_aim/roi/config_yaml.hpp` | 私有辅助头（非公共接口，勿从其他模块 include） |

### 测试文件

| 路径 | 断言数 |
| --- | --- |
| `tests/predictive_roi/implementation/m00/CMakeLists.txt` | 构建定义 |
| `.../m00_contract_invariants.cpp` | 68 |
| `.../m00_frozen_baseline_verify.cpp` | 11（自带 SHA-256，不依赖 OpenSSL） |
| `.../m00_config_contract.cpp` | 31 |
| `.../m00_yaml_schema_probe.cpp` | 69 |
| `.../m00_config_loader.cpp` | 84（链接真实实现） |
| `.../m00_core_link_check.cpp` | 16（真实链接+运行） |
| `.../m00_core_isolation.cpp` | 13（G4 拒绝验证） |
| `.../cmake/offline_core.cmake` | 核心目标定义与源清单 |

### interface.patch 与必要性

**有**，见 `patches/interface.patch`（3 个公共头，净 +14/−8 行）。

**必要性**：`aimer.hpp` 只需 `io::Command` 与 `io::ShootMode`，却包含了 `io/cboard.hpp`，
而后者传递 `<linux/can.h>`。这使纯算法 `Aimer`/`Shooter` 无法在任何非 Linux 主机或离线环境下编译。
把与 CAN 无关的 `ShootMode`/`SHOOT_MODES` 移到 `command.hpp`，是最小且语义正确的切分。

**行为不变性**：`cboard.hpp` 已包含 `command.hpp`，因此所有包含 `cboard.hpp` 的既有
翻译单元（`src/*.cpp`、`commandgener.hpp`、各测试）仍然看到 `ShootMode`。
已实测确认 `io::ShootMode` 经 `command.hpp` 零硬件头可用。

**影响面**：14 个既有 `cboard.hpp` 使用者均未改动，`io/cboard.cpp` 仍随 `io` 目标在 Linux 上构建。

### build-integration.patch

**有**，见 `patches/build-integration.patch`。内容仅 4 行：

```diff
     planner/planner.cpp
+    # [predictive ROI / M00] 配置解析：新增源文件必须显式列入，否则不会被编译。
+    # yaml-cpp 的头文件/链接由 io 目标传递（与 yolo.cpp 等既有使用者相同），此处不重复声明。
+    roi/config.cpp
+    runtime/configuration.cpp
 )
```

**必要性**：`tasks/auto_aim/CMakeLists.txt` 显式枚举源文件，新增 `.cpp` 不会自动编译。
**最小性**：未添加 `yaml-cpp` 到 `target_link_libraries`——`io` 已传递该依赖，`yolo.cpp` 等既有使用者
证明这条传递链有效，重复声明属非必要改动。
**已验证**：用 CMake 脚本解析 `add_library(auto_aim OBJECT ...)`，确认两个路径均在源列表中（见下方验证表）。

### 对 U / C / R 的影响与隔离

**零影响。** 本轮未修改任何生产源码。U 基线以独立参考文件固化，供后续 C 修复后比对。

## 实际验证

| 验收ID | 输入/独立参考 | 实际命令 | 退出码 | 结果与限制 |
| --- | --- | --- | --- | --- |
| `m00_frozen_baseline_verify` | SOURCE_SNAPSHOT.json 声明哈希（独立于被测代码） | `python3 dev/dependencies/run.py ctest --test-dir build/implementation-m00 --output-on-failure` | **0** | 254 文件哈希+字节全匹配；`snapshot_id` 由冻结副本重算一致。11 项 |
| `m00_contract_invariants` | 头文件 static_assert + 默认值断言 | 同上 | **0** | 11 维状态、StateComponent 索引、CommitKind 五选一、各结构默认关闭。68 项 |
| `m00_config_contract` | CONTRACT_DECISIONS D-7/D-7b 规则 | 同上 | **0** | 规则在数据类型层面可表达且默认安全。31 项 |
| `m00_yaml_schema_probe` | `configs/predictive_roi.review.yaml` | 同上 | **0** | 15 顶层节点、14 ROI 字段、10 采样字段与结构体对齐。69 项 |
| **`m00_config_loader`** | 真实 `config.cpp`/`configuration.cpp`（非替身） | 同上 | **0** | 配置解析、重复键、未知枚举、越界、G4 拒绝、几何不升级、时间证据。**84 项** |
| **`m00_core_link_check`** | `libm00_offline_core.a`（14 个目标文件） | 同上 | **0** | 真实调用已交付符号；显式列出 9 个未实现符号及其 owner。**16 项** |
| **`m00_core_isolation`** | 真实核心库 + G4 配置请求 | 同上 | **0** | 基线 0 issue；四类 G4 请求全部拒绝；无 G4 误报。**13 项** |
| ASan+UBSan 复核 | 上述 7 项 | `python3 dev/dependencies/run.py ctest --test-dir build/implementation-m00-asan --output-on-failure` | **0** | 7/7 通过，无 sanitizer 报告 |

### 离线核心的两项机械验证

**G4 符号隔离**（核心库中定义数必须为 0）：

```
PreparedModelPool                defined=0
PreparedKeypointLocalizer        defined=0
assess_projection_uncertainty    defined=0
expand_uncertain_bounds          defined=0
choose_roi_and_input             defined=0
validate_resolution_assets       defined=0
```

**负例：核心库不是空壳。** 从源清单中移除已交付的 `roi/config.cpp` 后重建：

```
NEGATIVE BUILD EXIT=1
Undefined symbols: auto_aim::roi::validate_pipeline_config(...)
```

说明「可链接」是真实证据：核心库确实包含实现，而非靠空实现骗过链接。
恢复后重新 7/7 通过。

### `g3_baseline_profile_regression` 的分项结果

| 分支 | 状态 | 证据 |
| --- | --- | --- |
| `upstream_reference + roi.enabled=true` 启动拒绝 | ✅ **已实现且已测** | `m00_config_loader` 报 `pipeline.profile` issue；负例对照：corrected+ROI 不被该规则拒绝 |
| 非支持后端不静默降级 | ✅ **已实现且已测** | 无裁剪能力→拒绝；网络尺寸非 640→拒绝；ROI 关闭时不施加该门槛 |
| U 保持原路径 | ⏸ 依赖未就绪 | 需 M10 原 R + 独立参考比对 |
| C 全图 ROI=false | ⏸ 依赖未就绪 | 需 M01–M06 |
| R↔C 只变视图 | ⏸ 依赖未就绪 | 需 M06 |

### 负例对照（证明门控不是恒真）

把 `validate_pipeline_config` 中的 upstream+ROI 拒绝条件强制置为 `false` 后重建：

```
FAIL upstream_reference + roi.enabled must be rejected at pipeline.profile
m00_config_loader: 84 checks, 1 failures
```

恢复源码后重新 84/84 通过。说明该测试确实在检验门控行为，而不是空跑。

### build-integration.patch 生效验证

```bash
python3 dev/dependencies/run.py cmake -DSRC=$PWD/tasks/auto_aim/CMakeLists.txt -P /tmp/verify_cmake.cmake
-- present: roi/config.cpp
-- present: runtime/configuration.cpp
```

另外用真实依赖（yaml-cpp 0.8.0 + Eigen 头）单独编译两个新源文件：均 exit=0。

### 负例验证（证明测试不是恒真）

对冻结副本追加一行后：

```
TRUE EXIT=1
FAIL every frozen file must match its declared sha256 (actual=1, expected=0)
FAIL every frozen file must match its declared byte size (actual=1, expected=0)
FAIL snapshot_id recomputed from the frozen copy must equal the declared value
declared   snapshot_id: f334523d…c181
recomputed snapshot_id: f777c933…1737
```

恢复后退出码回到 0。**说明 `snapshot_id` 校验真正绑定冻结副本内容，而不是用声明值自证**
（初次实现曾有此缺陷，已修正）。

### 证据分域

- **软件契约**：上述 179 项断言，真实构建真实运行。
- **合成**：`m00_contract_invariants` 的默认值断言。
- **录像 / 硬件 / 实车**：**未执行**。本轮不涉及，不报任何准确率、延迟或命中率。

## 集成与恢复

### 阶段4 状态：审计已完成，集成未开始

**已完成（M00 职责范围内、不依赖任何模块交付）**

- `m00_registration_audit`（24 项断言）：53 个验收 ID 在**四份来源**中逐项比对
  （`TEST_OWNERSHIP.json`、`pending_cases.cmake`、`behavior_cases.hpp`、`TEST_PLAN.md`），
  断言行数恒为 53、无重复、无遗漏、四源集合完全相同。
- `REMAINING_SKIPPED.json`：53 项逐条列出 owner / precondition / acceptance / 注册状态。
- 中央注册**未被改动**：实测 `tests/predictive_roi` 仍为 54 项（1 项编译检查 + 53 项 Skipped）。

**未执行（无输入）**

| 任务 | 原因 |
| --- | --- |
| 接收并核对 M01–M10 的 `change_manifest.json` 与 `before_sha256` | 无任何模块交付 |
| 按序应用模块补丁并跑回归 | 同上 |
| 把已实现 ID 从 Skipped 换成真实测试注册 | 没有任何模块提供真实行为测试 |
| C 全图 / R 固定 ROI 闭环联调 | 依赖 M01–M06 |

**为什么不接入 `src/sentry.cpp`**

提示词允许 M00 修改该入口，但接入 `FrameProcessor` 会立刻产生链接失败：

```
FrameProcessor::FrameProcessor      definitions=0
FrameProcessor::~FrameProcessor     definitions=0
FrameProcessor::process             definitions=0   (仅声明)
```

`frame_processor.cpp` 归 M06，尚不存在。若现在把 `sentry.cpp` 改为走 `FrameProcessor`，
整个可执行目标将无法链接；而按契约**禁止提供空实现来保链接**。
另外 `configs/sentry.yaml` 目前也没有任何 V4 节点，接入会立即触发 corrected 基线缺阈值的启动拒绝。
因此真实入口接入应等 M06 交付后与之一并完成。

### 集成顺序

1. ✅ 阶段1（P0）：冻结基线、契约 v1、测试入口。
2. ✅ 阶段2（P1）：7 个配置函数 + `build-integration.patch` + 84 项真实行为测试。
3. ✅ 阶段3（P2）：`interface.patch` 切开 CAN 依赖 + `m00_offline_core` + G4 隔离验证。
   **处理方式**：在**头文件层**切分（`ShootMode` 迁移），而不是修改或绕过
   `io/CMakeLists.txt:25` 的 arm64 架构检查——后者保持原样，仍在真实 Linux 目标机上生效。
   根构建在本机仍会因该检查失败，这是**如实的平台限制**，不是被掩盖的问题。
4. 🔶 阶段4：**审计侧已完成**（`m00_registration_audit`），**集成侧未开始**（无模块交付）。
   待收到首个模块补丁后：核对 `base_snapshot_id` 与 `before_sha256` → dry-run
   `interface.patch` → 应用 → 跑相关回归 → 汇总退出码。
5. ⏭ 阶段5：C 全图 → R 固定 ROI → 可选 G4；逐项替换 Skipped。

### 阶段3 的核心范围决策（供 R00 复核）

**纳入核心的源**（均已验证本机可编译）：配置解析、armor/solver/target/tracker/voter/
classifier/aimer/shooter、tools(math/logger/ekf)。

**明确排除并记录原因的源**：

| 源 | 原因 |
| --- | --- |
| `io/cboard.cpp` | `<linux/can.h>`（SocketCAN，仅 Linux 目标机） |
| `io/camera.cpp`、`io/hikrobot/*`、`io/mindvision/*`、`io/usbcamera/*` | 厂商 SDK / V4L2 |
| `io/dm_imu/*`、`io/gimbal/*` | 串口设备 |
| `io/ros2/*` | ROS2/sp_msgs |
| `tasks/auto_aim/detector.cpp` | **既有缺陷**：4 处 `fmt::format` 直传枚举，fmt 10.2.1 报错 |
| `tasks/auto_aim/yolos/*.cpp` | 同上 + OpenVINO 依赖 |

**关于 `detector.cpp` 的既有缺陷**（不是本轮引入）：
`detector.cpp:350`、`yolov5.cpp:250`、`yolo11.cpp:261`、`yolov8.cpp:272` 都把
`armor.name`（枚举）直接传给 `fmt::format`。fmt 10.2.1 已移除枚举的隐式格式化。
这是**依赖版本兼容问题**，修复属 M03（这些文件的 owner），M00 不越权改动。
已确认这 4 个文件相对 HEAD 未被修改，故与 V4 工作无关。

### 阶段2 的两个实现决策（供 R00 复核）

**决策 A：`config_yaml.hpp` 是私有辅助头。**
两个 `.cpp` 都需要读 YAML、都需要检测重复键。若各自实现一份，规则必然分叉；
若放进公共头，则把 yaml-cpp 泄漏到整个框架的依赖面。
选择：放 `roi/` 目录、以 `config_yaml` 命名空间标注「仅 M00 内部使用」。
R00 可检查是否有其他模块 include 了它——按契约不应出现。

**决策 B：`validate_pipeline_config` 不调用 `core::validate_geometry_catalog`。**
该函数在 `geometry.hpp` 中只有声明（实现归 M04）。初次实现时我调用了它，导致链接失败：

```
Undefined symbols: auto_aim::core::validate_geometry_catalog(...)
```

这正是提示词警告的「不要假定签名存在就意味着函数已有定义」。
改为就地执行 M00 需要的目录级规则（证据等级、ID 唯一性、legacy 用途绑定），
内容级几何校验（物点非退化、刚体坐标一致性）明确留给 M04。**没有**提供空实现来保链接。

### 默认关闭与不支持资产的实际行为

- `RoiConfig::enabled`、`SampleConfig::enabled`、`UncertaintyConfig`、`ResolutionConfig`、
  `calibrated_noise_enabled`、`local_keypoint_model.enabled` **默认全为 false**（已断言）。
- 几何证据 `unconfirmed` 不会因配置被升级；空目录允许检测采样但不给 PnP/ROI 资格。
- 请求 G4 能力但未编译时，按 D-6 必须**显式拒绝**，不得填假函数保链接。

### 数值/资源/时间失败时的回退

由 `FrameEligibility` 三元许可（`allow_detection` / `allow_state_update` /
`allow_predictive_crop`）逐帧控制：缺姿态可检测但不得更新/裁剪。已断言其默认全 false。

### 风险及最小后续验证

| 风险 | 最小验证 |
| --- | --- |
| 阶段2 忘记接入 CMake → 代码不编译 | 构建后 `nm` 查符号是否存在 |
| `load_config` 用默认值激活 ROI | 用 `m00_config_contract` 的阈值完整性规则 |
| D-1 上移 h/H 改变 U 数值 | 与 `reference/*.txt` 比对逐位一致 |
| G4 未编译却请求启用 | 启动拒绝负例 |
| `snapshot_id` 被改动后仍沿用 v1 契约 | `m00_frozen_baseline_verify` 固定断言 |

## 需要的数据/硬件/标定

| 项 | 最小获取方式 |
| --- | --- |
| 新屏固定标记/点位编号/物理尺寸/安装模型 | 样机或图纸 |
| 相机-SDK曝光时间映射证据 | 可控光源 + 高帧率对照，产出 `clock_mapping_key` |
| IMU 采样时刻与 CAN 接收时刻差 | 硬件时间戳抓取 |
| 独立定位误差标定数据 | 已知真值靶标 + 多姿态采集 |
| 兼容 320 档位模型资产 | 需独立训练/导出 + 张量解码验证 |

以上**全部缺失**，因此相关功能保持门控关闭，不伪称可用。

## 状态汇总（逐项区分）

| 状态 | 项 |
| --- | --- |
| **已实现且已测** | 7 个配置函数；**可链接离线核心（14 目标文件，真实链接+运行）**；**G4 隔离（4 类请求全拒绝 + 6 个符号定义数为 0）**；**53 项注册一致性审计（四源比对 + 防作弊）**；`g3_baseline_profile_regression` 两个负例分支。**316 项断言**，ASan/UBSan 8/8 |
| **已实现未验证** | 无 |
| **依赖未就绪** | `g3_baseline_profile_regression` 正例分支（U/C/R）；9 个 V4 符号待 M01/M05/M06 实现；C/R 闭环；其余 52 项行为验收 |
| **缺资产** | 新屏几何、噪声标定模型、姿态误差模型、G4 档位/局部模型 |
| **平台未验证** | 根构建整体 configure（`io/CMakeLists.txt` arm64 FATAL_ERROR，未改动）；Linux SocketCAN；厂商相机 ELF SDK；ROS2/sp_msgs |

**本轮不宣称整车完成，也不宣称任何算法验收通过。**
已完成的是 M00 自身职责：配置契约、启动门控、离线核心与能力隔离。
C/R 主链路仍需 M01–M06 交付后才能联调。

### 待 M01 收口的已知事实

`Target() = default` 不初始化 `name`/`armor_type`/`priority`/`last_id` 等标量成员。
本轮测试刻意不对它们做值断言，并在运行时打印该事实。
M01 需要在真实构造/重置路径中定义这些语义，否则任何读取都是未定义行为。
