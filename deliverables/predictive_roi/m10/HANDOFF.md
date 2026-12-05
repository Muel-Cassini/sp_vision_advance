> 2026-12-04：本模块已进入中央集成；以下原交接为历史记录。当前状态和命令见 [集成复核](../integration/INTEGRATION_CHECK.md)。原分模块接入补丁已被完整冻结基线补丁替代。

# M10 交接：质量记录与校准噪声门控

**状态：源码已实现、已编译、已测试。1/1 测试通过，48 项断言，ASan+UBSan 1/1 通过。**
**默认 R 与旧几何模型逐项一致；没有真实标定资产，因此校准路径只验证门控，不声明精度。**

- 冻结基线：`f334523db462d8f2cebb110e6c5363327e486fb46561e59252295e033993c181`
- 契约版本：`M00-CONTRACT-v1`
- 阶段：P4 条件扩展（前置 M00/M01/M05）
- 分支：`codex/predictive-roi-framework`

---

## 0. 状态总表（按类别，不写“全部完成”）

| 项 | 状态 |
| --- | --- |
| 默认 legacy R 逐项回归（独立算例，容差 1e-12） | **已实现且已测** |
| 质量记录帧键/变换/权重/点义/几何绑定，confidence 不作方差 | **已实现且已测** |
| 资产校验、尺寸/权重/点义/帧/标定键匹配与回退原因 | **已实现且已测** |
| 像素误差 → 4 维观测传播（保留相关项） | **依赖未就绪**（`NoiseCalibrationAsset` 只有元数据，无模型形式/单位/版本/来源载荷，需 M00 最小数据契约） |
| 真实角点协方差标定资产 | **缺资产** |
| 关联门控与后验共用同一 R 的端到端 | **依赖未就绪**（`choose_measurement_noise` 尚无调用方，接入属 M00/M05） |
| 整车链路 / 实车表现 | **平台未验证** |

---

## 1. 实现范围

| 文件 | 类型 | 说明 |
| --- | --- | --- |
| `tasks/auto_aim/observation/quality.cpp` | 新增 | `make_quality_record`、`validate_noise_assets`、`choose_measurement_noise` |

**没有改动任何公共头文件。** `interface.patch` 为空文件。

## 2. 关键决策与实现位置

| 契约 | 实现 |
| --- | --- |
| 默认 R = 旧几何 R | `legacy_geometry_R` 与 `association.cpp` 的 `legacy_measurement_R` 同式：`R00=R11=4e-3`、`R22=log(|Δangle|+1)+1`、`R33=log(|distance|+1)/200+9e-2`，其余为 0 |
| 默认行为不变 | `calibrated_noise_enabled=false` 时永远返回 legacy R，并给出 `calibrated_noise_disabled` 原因 |
| 质量记录绑定本帧 | `make_quality_record` 复制 transform/帧键/权重键/点义键/几何键，不做跨帧借用 |
| confidence 不是方差 | `independent_keypoint_error_px` 仅由四个角点的**显式标定协方差**与标定键推出，取最大方差平方根；缺任一项即 `nullopt`，绝不使用 `confidence` |
| 校准资产必须独立验证 | `validate_noise_assets` 要求启用即给资产、键唯一非空、独立数据集键、权重/点义绑定、网络尺寸正数、`independently_validated=true` |
| 资产必须逐项匹配 | 权重键、点义键、网络尺寸、transform 帧键、姿态标定键全部匹配才使用校准 R |
| 退化不靠小方差放行 | 距离 ≤ 0、角点深度 ≤ 0、重投影非有限 → 明确 fallback 原因 |
| 校准 R 必须对称 PSD | 非对称/非 PSD 直接回退到 legacy R，并记录 `calibrated_R_not_psd` |
| 回退原因可追溯 | 每个回退都带字符串原因，不静默使用 legacy R |

### 回退原因（实现中实际使用的字面量）

```text
calibrated_noise_disabled
no_matching_validated_calibration_asset
quality_missing_weight_or_keypoint_binding
quality_transform_frame_mismatch
pose_calibration_key_mismatch
pose_missing_calibrated_R
degenerate_distance
degenerate_corner_depth
degenerate_reprojection_error
calibrated_R_not_psd
```

## 3. 真实命令与退出码

```bash
python3 dev/dependencies/run.py cmake -S tests/predictive_roi/implementation/m10 -B build/implementation-m10 -G Ninja
python3 dev/dependencies/run.py cmake --build build/implementation-m10 --parallel 2
python3 dev/dependencies/run.py ctest --test-dir build/implementation-m10 --output-on-failure
```

| 步骤 | 退出码 |
| --- | --- |
| configure | 0 |
| build | 0 |
| ctest | 0（1/1 通过） |
| ASan+UBSan ctest | 0（1/1 通过） |

ASan 构建：

```bash
python3 dev/dependencies/run.py cmake -S tests/predictive_roi/implementation/m10 -B build/implementation-m10-asan -G Ninja \
  -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" \
  -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined"
python3 dev/dependencies/run.py cmake --build build/implementation-m10-asan --parallel 2
UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 python3 dev/dependencies/run.py ctest --test-dir build/implementation-m10-asan --output-on-failure
```

macOS 的 ASan 不支持 `detect_leaks=1`（开启即 abort），因此只报告越界/UAF 与 UBSan 结果，
不声称泄漏检测通过。

## 4. 测试与验收 ID

| 测试 | 断言 | 验收 ID |
| --- | --- | --- |
| `m10_quality_legacy_noise` | 48 | `g4_noise_legacy_and_calibration_gate` |

测试分 6 节：

1. 关闭校准 → R 与**测试内独立实现**的 legacy 公式逐元素一致（容差 1e-12），
   且质量元数据（模糊、贴边）不改变 R；
2. 质量记录携带真实坐标/帧键/权重/点义/几何；误差来自四个显式协方差，
   去掉一个角点协方差或去掉标定键后不再给出误差；
3. 校准资产门控：启用无资产、未独立验证、无独立数据集键、重复键全部拒绝；关闭时无资产合法；
4. 兼容资产使用校准 R；权重/点义/网络尺寸/帧键/姿态标定键任一不匹配都回退，
   且回退 R 仍等于 legacy R；
5. 退化几何（零/负距离、零深度、非有限重投影、非 PSD R）全部回退并给出原因；
6. 噪声选择结果与 `association.cpp` 的旧公式一致。

## 5. 负向对照

| # | 植入缺陷 | 结果 |
| --- | --- | --- |
| A | 删除校准 R 的 PSD 检查 | `m10_quality_legacy_noise` 失败 2 项（非 PSD 被接受） |

已还原，还原后 1/1 通过。

## 6. 明确未实现 / 受限项

| 项 | 状态 | 原因 |
| --- | --- | --- |
| 真实角点协方差标定资产 | **缺资产** | 仓库没有按权重/点义/网络尺寸绑定的独立标定文件；测试使用显式合成协方差 |
| 真实噪声统计验证 | **未执行** | 需要独立重复测量数据；代码只做门控与合法性检查 |
| 校准带来的跟踪收益 | **未执行** | 无真值轨迹/实车数据，不能声明精度或 NIS 改善 |
| 关联与后验共用同一 R 的端到端 | **未验证** | 本模块只返回 R；实际融合在 M05 的 `apply_accepted_observations`，本次未跑整车关联链路 |
| 把 confidence 当方差 | **明确禁止** | 代码路径中没有任何 `confidence → 方差` 映射 |
| 完整整车链路 | **平台未验证** | 本机 macOS ARM 无 CAN/厂商 SDK/ROS2 |

## 7. 需要 M00 集成的事项

1. `tasks/auto_aim/CMakeLists.txt` 需加入 `observation/quality.cpp`，见
   `patches/build-integration.patch`（与 M08/M09 共用同一补丁）。
2. `association.cpp` 的 `legacy_measurement_R` 仍是匿名命名空间函数，当前与 `quality.cpp`
   的复制实现同式但**不共享代码**。若 M00 允许改 `association.cpp`，建议把它提为可复用函数，
   避免两处公式漂移；本次按所有权约束未改动。
3. **没有公共头文件变更**，`interface.patch` 为空。

## 8. 集成验证

中央 CMake 与顶层 `sp_vision` 构建的实测结果、补丁应用顺序、被排除的基线损坏源文件，
见 `../m08/INTEGRATION_CHECK.md`（M08/M09/M10 共用，含真实命令与退出码）。
核心结论：G4 五个源文件在中央源列表上下文内编译通过（退出码 0），
无重复符号、无新增未定义符号；**整车 `sp_vision` 目标未在本机构建**。

## 8. 接口缺口（交 M00 决策）

1. **`NoiseCalibrationAsset` 没有误差模型载荷。** 当前字段只有
   `calibration_key / independent_dataset_key / definition / network_size / independently_validated`，
   没有模型形式、单位、适用范围、版本、独立数据来源或参数，也没有“像素误差 → 4 维观测”
   所需的映射参数。
   因此本模块**无法**实现要求 5（保留相关项的像素误差传播）；现在的校准路径只消费
   `PoseHypothesis::calibrated_measurement_R` 这个**外部已算好的 4 维 R**，并保留其非对角项。
   如果要在本模块内做传播，需要 M00 先冻结一个最小数据契约（例如：像素协方差参数、
   `d(measurement)/d(pixel)` 的来源、单位、适用范围、版本、独立数据来源键），
   本模块再补实现与测试。**在此之前不得声称像素误差传播已实现。**
2. **`legacy_measurement_R` 不可跨 TU 复用。** 它在 `association.cpp` 匿名命名空间内。
   若要消除 `quality.cpp` 的公式复制，需要 M00 把它提升到公共头的最小 `interface.patch`；
   本次按所有权约束未改动。
3. **`choose_measurement_noise` 尚未被跟踪链路调用。** 属 M00 集成；在此之前
   “门控与后验共用同一 R”只能在单元层证明公式一致，不能声称端到端已生效。
