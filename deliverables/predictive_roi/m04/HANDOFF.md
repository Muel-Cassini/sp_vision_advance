# M04 交付说明：几何资产解析、受检 PnP 与支撑区域投影

> 契约依据：`M00-CONTRACT-v1`
> 基线：`snapshot_id = f334523db462d8f2cebb110e6c5363327e486fb46561e59252295e033993c181`

## 实现范围

| 接口 | 文件 | 状态 |
| --- | --- | --- |
| `evaluate_geometry_readiness` | `tasks/auto_aim/core/geometry.cpp`（新建） | 已实现且已测 |
| `validate_geometry_catalog` | 同上 | 已实现且已测 |
| `resolve_geometry` | `tasks/auto_aim/observation/geometry_resolver.cpp`（新建） | 已实现且已测 |
| `Solver::solve_observations_checked` | `tasks/auto_aim/solver.cpp` | 已实现且已测（合成投影） |
| `Solver::legacy_reference_geometry` | 同上 | 已实现，**未单独测试** |
| `Solver::reproject_armor_checked` | 同上 | 已实现且已测（合成投影） |

## 契约 2 的核心：两个资格必须独立

这是本模块最容易做错、也最重要的一条：

```
物点/安装完整 + 缺 ROI 支撑  →  allow_pnp = true,  allow_predictive_projection = false
未知物点                     →  allow_pnp = false, allow_predictive_projection = false
```

我把"缺支撑区域"单独判定，绝不因为它把 PnP 一起关掉。
负例验证：让缺支撑也拒绝 PnP → 3 项失败。

## 证据分级

| 证据 | 部署 | 兼容性实验（policy + use + 数据集键） |
| --- | --- | --- |
| `confirmed` | 允许（仍需权重/点义绑定） | 允许 |
| `legacy_reference` | **拒绝** | 允许 |
| `unconfirmed` | 拒绝 | 拒绝 |

`legacy_reference` 即使策略允许，也必须 `use == legacy_compatibility_experiment`
**且** `compatibility_dataset_key` 非空——否则实验范围无界。

## 我修正的真实缺陷：类别匹配形同虚设

`resolve_geometry` 最初的 `class_matches` 只检查字段非空，**从不比较实际类别**：

```cpp
// 错误版本：只判断"有没有声明"
if (geometry.armor_name.empty() || geometry.armor_type.empty()) return false;
return true;   // ← "one" 也能匹配 "three" 的几何
```

后果：一个 `two` 装甲会被用 `three` 的物理尺寸解 PnP，产生看似合法但物理错误的位姿。

修正为真正还原类别并比较（v5 走 number→name/type 映射，v11 走 `armor_properties`）。

**这个缺陷最初没被测试抓到**——我的负例第一次运行时 0 失败。
补测了类别不匹配、v11 类别错配、无类别信息三种情形后，该负例才触发 3 项失败。

## 两个我最初搞错的物理约定

### 1. 相机光轴不是世界 +Z

`standard3.yaml` 的 `R_camera2gimbal` 使相机光轴指向云台系的 `R_cg[:,2] ≈ (0.992, -0.025, -0.127)`，
**不是** `(0,0,1)`。我最初把目标放在世界 `(0,0,2)`，实际落在了相机侧后方。

正确的"相机系 `(0,0,d)`"对应世界点：

```
t_world = R_cg · (0,0,d) + t_cg
```

漏掉 `t_cg` 平移项会把目标放到相机后方。

### 2. `measurement[2]` 是世界原点距离，不是相机距离

相机光心相对世界原点有 `t_camera2gimbal` 偏移，所以目标距离记为 2.128m 而非 2.0m。
断言必须用 `|t_world|`，不能用相机距离。

## 一个必须诚实说明的物理限制

**单张图像无法区分正负深度。** 相机背后 `(0,0,-2)` 的点与前方 `(0,0,+2)` 的点
投影到**完全相同**的像素，因为透视投影把 `z` 和 `-z` 映射到同一位置。

所以测试计划里"负深度"的含义只能是：
- 解出的位姿**不能**有 `z < 0`（这是硬约束，已验证）；
- 而不能要求"相机背后的点必须被拒绝"——那在物理上不可判定。

我的实现保证 `minimum_corner_depth_m > 0` 且 `translation_camera_m[2] > 0`，
把镜像解当作一个**几何自洽的合法解释**保留下来，交由整帧关联和先验判别。

## 真实命令与退出码

```bash
SP_VISION_DEP_RUNNER="/Users/angelina/Documents/ChatGPT/RobotMaster/sp_vision_25/dev/dependencies/run.py"
python3 "$SP_VISION_DEP_RUNNER" cmake -S tests/predictive_roi/implementation/m04 -B build/implementation-m04 -G Ninja
python3 "$SP_VISION_DEP_RUNNER" cmake --build build/implementation-m04 --parallel 2
python3 "$SP_VISION_DEP_RUNNER" ctest --test-dir build/implementation-m04 --output-on-failure
```

| 配置 | 退出码 | 结果 |
| --- | --- | --- |
| configure | 0 | — |
| build | 0 | — |
| ctest | 0 | 4/4 通过 |
| ASan + UBSan | 0 | 4/4 通过，无报告 |

### 断言明细（127 项）

| 测试 | 断言 | 主责验收 ID |
| --- | --- | --- |
| `m04_geometry_binding` | 53 | `g0_geometry_definition_binding` |
| `m04_catalog_validation` | 12 | 边界补充 |
| `m04_pnp_ambiguity` | 35 | `g0_pnp_failure_and_ambiguity` |
| `m04_evidence_only` | 27 | `g0_pnp_image_evidence_only` |

## 验收 ID 结果

| 验收 ID | 状态 | 依据 |
| --- | --- | --- |
| `g0_pnp_failure_and_ambiguity` | **已实现且已测** | 合成投影可复现（残差 < 0.01px）；未知物点不调用 PnP；点数不匹配拒绝；非有限角点拒绝；负深度保证正 z；共线输入不产出"干净"解 |
| `g0_geometry_definition_binding` | **已实现且已测** | 权重/点义/类别三者严格匹配；confirmed 仍需绑定；legacy 只在限定实验中可用；目录版本必填 |
| `g0_pnp_image_evidence_only` | **已实现且已测** | 相同角点 → 位姿逐位相同；ID/置信度不影响几何；20px 位移确实改变 yaw（对照，证明前几条非恒真） |

## 负例验证（全部被检出）

| 负例 | 失败数 |
| --- | --- |
| 缺 ROI 支撑也拒绝 PnP | 3 |
| confirmed 不做权重绑定 | 3 |
| legacy 可用于部署 | 3 |
| 类别不比较 | 3 |

## 未实现 / 受限项

| 项 | 状态 | 原因 |
| --- | --- | --- |
| `legacy_reference_geometry` | **已实现未验证** | 需真实旧赛季数据验证常数正确性；本机无此类资产 |
| 真实图像 PnP 精度 | **缺资产** | 无标注图；合成投影只证明几何正确性，不证明检测精度 |
| 双解判别 | **依赖未就绪** | 单帧无法确定哪个解正确；需 M05/M06 的整帧关联与先验 |
| 新屏几何资产 | **缺资产** | 新赛季物点/尺寸/安装未知，`legacy_reference_geometry` 只抽取旧常数 |
| 自车平移补偿 | **未实现** | 相机外参平移 ≠ 车辆世界位移，按规则 7 不宣称 |

## 需要的数据

| 数据 | 用途 | 最小获取方式 |
| --- | --- | --- |
| 新屏物点坐标与倾角 | 确认几何资产 | 实物测量 + 标定板验证 |
| 旧赛季实拍图 | 验证 legacy 常数 | 历史录像 + 已知距离目标 |
| 相机-云台外参复标 | 保证光轴方向正确 | 标定板多姿态采集 |

**在拿到新屏资产前，几何目录应保持为空**——本实现允许空目录（只检测采样），
不会因为缺几何而伪造 PnP 资格。

## 集成顺序

1. 应用 `patches/source.patch`（`solver.cpp`）。
2. 应用 `patches/build-integration.patch`（`auto_aim` 目标 +2 源）。
3. `interface.patch` 为空（三个方法均已在框架阶段声明）。
4. 测试独立运行。

## 关于测试中的合成屏

所有测试用的几何资产都是**虚构的合成屏**（135mm × 56mm 矩形），
标注为 `synthetic_test_asset`。它们只用于验证坐标变换与求解路径的正确性，
**不能据此确认新屏结构**，也不构成任何准确率证据。
