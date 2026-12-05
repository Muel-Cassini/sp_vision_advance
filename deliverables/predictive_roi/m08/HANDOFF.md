> 2026-12-04：本模块已进入中央集成；以下原交接为历史记录。当前状态和命令见 [集成复核](../integration/INTEGRATION_CHECK.md)。原分模块接入补丁已被完整冻结基线补丁替代。

# M08 交接：可回退的不确定性 ROI 边界

**状态：源码已实现、已编译、已测试。2/2 测试通过，238 项断言，ASan+UBSan 2/2 通过。**
**不声称概率覆盖率，也不声称真实 ROI 收益；默认 `enabled=false`，缺证据不填零。**

- 冻结基线：`f334523db462d8f2cebb110e6c5363327e486fb46561e59252295e033993c181`
- 契约版本：`M00-CONTRACT-v1`
- 阶段：P4 条件扩展（前置 M00/M01/M04/M06）
- 分支：`codex/predictive-roi-framework`

---

## 0. 状态总表（按类别，不写“全部完成”）

| 项 | 状态 |
| --- | --- |
| 保守边界、缺证据回退、模型下限、切换边际、超限回全图 | **已实现且已测** |
| 数值雅可比 + 独立参考协方差的逐元素比对 | **已实现且已测** |
| `calibrated_linearized` 的概率覆盖率 | **已实现未验证**（无独立真值/统计样本，代码只置标志） |
| 6 维姿态协方差的左右乘与坐标系顺序 | **依赖未就绪**（M00 未冻结，当前写死为 imuabs 左乘 + 世界平移） |
| 真实姿态误差协方差、真实图像时刻方差 | **缺资产** |
| 整车链路 / 实车表现 | **平台未验证** |

---

## 1. 实现范围

| 文件 | 类型 | 说明 |
| --- | --- | --- |
| `tasks/auto_aim/roi/uncertainty.cpp` | 新增 | `assess_projection_uncertainty`、`expand_uncertain_bounds`、`validate_uncertainty_config` |

**没有改动任何公共头文件。** `interface.patch` 为空文件。

## 2. 关键决策与实现位置

| 契约 | 实现 |
| --- | --- |
| 状态 P 传播到原图支撑点 | 数值雅可比 `∂(u,v)/∂x[11]`，状态协方差按 `J P Jᵀ` 传播；逐支撑点输出 2×2 |
| 姿态/时间误差传播 | 6 维姿态协方差按同一基准做数值雅可比；时间方差按等向膨胀，只用其范数 |
| 缺项不填零 | 缺姿态 → `pose_unavailable`；缺时间/姿态证据 → 只保留保守 margin，`covariance_px2` 保持 `nullopt` |
| 小 P 不代表可靠 | 模型偏差下限 `minimum_model_margin_px` 始终保留；`conservative_envelope` 不使用 sigma 倍数 |
| 无联合模型不宣称覆盖 | `probability_coverage_supported` 仅在“姿态协方差 + 时间协方差 + 已独立验证 + calibrated 模式 + 数值雅可比成功”同时成立时为 true |
| 装甲切换/漏检独立扩张 | `armor_switch_or_model_mismatch` 额外加 `switch_margin_px`，不依赖状态 P |
| 非法/过大仍回全图 | 扩张后重新检查图像边界、最小裁剪尺寸、最大面积比；失败返回原因，不返回假框 |
| 关闭即消融 | `enabled=false` 时 `expand_uncertain_bounds` 原样返回基础 ROI，逐字段不变 |

### 6 维姿态协方差约定（未获 M00 冻结时只写回标签、不用于概率）

代码显式声明并写回 `error_model_key`：

```text
pose6 = rotvec_imuabs_left(rad), translation_world(m)
[0..2] R' = Exp(δ) · R_imubody_to_imuabs，δ 在 imuabs 系，单位 rad
[3..5] 相机原点世界平移 δ，等价于世界点平移 −δ，单位 m
```

- 该约定在 `camera_pose_covariance` 有值但 `joint_error_model_validated=false` 时**不参与计算**，
  只记录 `:pose6_unvalidated`。
- 若 M00 后续冻结不同的左右乘/坐标系顺序，需要同步修改 `solver` 侧扰动的构造与本文件的
  `perturbed_frame`/`shifted_armor`，不能只改标签。

## 3. 真实命令与退出码

```bash
python3 dev/dependencies/run.py cmake -S tests/predictive_roi/implementation/m08 -B build/implementation-m08 -G Ninja
python3 dev/dependencies/run.py cmake --build build/implementation-m08 --parallel 2
python3 dev/dependencies/run.py ctest --test-dir build/implementation-m08 --output-on-failure
```

| 步骤 | 退出码 |
| --- | --- |
| configure | 0 |
| build | 0 |
| ctest | 0（2/2 通过） |
| ASan+UBSan ctest | 0（2/2 通过） |

ASan 构建：

```bash
python3 dev/dependencies/run.py cmake -S tests/predictive_roi/implementation/m08 -B build/implementation-m08-asan -G Ninja \
  -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" \
  -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined"
python3 dev/dependencies/run.py cmake --build build/implementation-m08-asan --parallel 2
UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 python3 dev/dependencies/run.py ctest --test-dir build/implementation-m08-asan --output-on-failure
```

本机 macOS 的 ASan 不支持 `detect_leaks`（工具直接报 `detect_leaks is not supported on this platform`），
因此泄漏检测结果不能引用；ASan 的越界/UAF 与 UBSan 未定义行为检查正常开启。

## 4. 测试与验收 ID

| 测试 | 断言 | 主责验收 ID |
| --- | --- | --- |
| `m08_uncertainty_floor_and_missing_errors` | 78 | `g4_uncertainty_floor_and_missing_errors` |
| `m08_uncertainty_jacobian_reference` | 160 | `g4_uncertainty_jacobian_reference` |

`m08_uncertainty_jacobian_reference` 用测试自己的 YAML 读取、四元数→旋转矩阵、
`R_armor2world`、相机外参和 `cv::projectPoints` 构造**独立数值参考**，再与
`assess_projection_uncertainty` 的 2×2 协方差逐元素比较（容差 1e-4）。
不使用被测函数生成期望值。

关键断言：

- 缺姿态/时间证据时 `covariance_px2 == nullopt`，`conservative_margin_px >= 模型下限`；
- `P=1e-12` 与 `P=1e4` 都**不能**改变模型下限；
- 非 PSD 姿态协方差、负时间方差、负距离/深度被明确拒绝；
- 未验证的 6 维姿态模型不被当作概率模型，`probability_coverage_supported=false`；
- 只有姿态协方差或只有时间协方差时同样不宣称覆盖；
- 关闭开关时扩张结果与 `build_roi_bounds` 逐字段一致；
- 装甲切换扩张包含稳定扩张，且多出至少两个 `switch_margin_px`；
- 面积超限时返回 `excessive_roi_area`，不带假 ROI。

## 5. 负向对照（证明测试会真的失败）

| # | 植入缺陷 | 结果 |
| --- | --- | --- |
| A | 保守 margin 去掉 `minimum_model_margin_px` | `m08_uncertainty_floor_and_missing_errors` 失败 14 项 |
| B | 概率覆盖判定去掉 `joint_error_model_validated` | `m08_uncertainty_jacobian_reference` 失败 13 项 |

两处改动均已还原，还原后 2/2 通过。

## 6. 明确未实现 / 受限项

| 项 | 状态 | 原因 |
| --- | --- | --- |
| 真实 6 维姿态误差标定 | **缺资产** | 仓库无 IMU/相机姿态误差协方差数据；测试使用明确标注的合成协方差 |
| 真实图像时刻误差方差 | **缺资产** | 无曝光/时间戳测量数据；字段保持 `nullopt` 或显式合成值 |
| 概率覆盖率验证 | **未执行** | 需要独立真值/统计样本；代码只在模型验证后开启标志，不输出覆盖率数字 |
| `calibrated_linearized` 的实车有效性 | **未执行** | 依赖 M00 冻结姿态扰动约定和独立标定数据 |
| 完整整车链路 | **平台未验证** | 本机 macOS ARM 无 CAN/厂商 SDK/ROS2 |

## 7. 需要 M00 决策/集成的事项

1. **姿态 6 维顺序与左右乘未冻结。** 当前实现按上面的显式约定执行；这是 M08 自己可确定的
   普通实现选择，但涉及跨模块数据格式，建议 M00 在契约中写死。
2. **公共 CMake**：`tasks/auto_aim/CMakeLists.txt` 需加入 `roi/uncertainty.cpp`，见
   `patches/build-integration.patch`。
3. **没有公共头文件变更**，`interface.patch` 为空。

## 8. 集成验证

中央 CMake 与顶层 `sp_vision` 构建的实测结果、补丁应用顺序、被排除的基线损坏源文件，
见同目录 `INTEGRATION_CHECK.md`（M08/M09/M10 共用，含真实命令与退出码）。
核心结论：G4 五个源文件在中央源列表上下文内编译通过（退出码 0），
无重复符号、无新增未定义符号；**整车 `sp_vision` 目标未在本机构建**。

## 9. 接口缺口（交 M00 决策）

1. **`expand_uncertain_bounds` 尚无调用方。** M06 的 `pipeline.cpp` 只在 `prepare` 里调用
   `assess_projection_uncertainty`，并没有把扩张结果写回 `prepared.bounds`。
   因此“启用后实际扩大 ROI”在整车链路上**没有生效**；本模块测试只证明函数本身正确。
   接入需要改 `tasks/auto_aim/roi/pipeline.cpp`（M06 所有权）。
2. **`sigma_multiplier` 的启用要求与 M06 不一致（已兼容）。** M06 的 pipeline 在
   `uncertainty.enabled` 时要求该字段存在，而保守包络并不使用它。
   本模块已改为“允许存在但在保守模式下忽略”，并加了断言；否则保守模式在真实链路
   永远无法启用。M00 可考虑在契约里写清该字段仅对 `calibrated_linearized` 有语义。
3. **6 维姿态扰动约定未冻结**，见第 2 节；若 M00 采用不同的左右乘/坐标系顺序，
   需要同时修改本文件与 solver 侧的扰动构造。
