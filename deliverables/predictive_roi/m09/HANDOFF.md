> 2026-12-04：本模块已进入中央集成；以下原交接为历史记录。当前状态和命令见 [集成复核](../integration/INTEGRATION_CHECK.md)。原分模块接入补丁已被完整冻结基线补丁替代。

# M09 交接：预热档位池、输入调度、可选局部定位与异步结果绑定

**状态：源码已实现、已编译、已测试。4/4 测试通过，118 项断言，ASan+UBSan 4/4 通过。**
**真实 640 模型已加载/编译/预热；没有真实的 320 关键点模型，也没有真实局部定位模型。**
**所有“通过”不包含检测精度、角点精度、命中率或硬件延迟。**

- 冻结基线：`f334523db462d8f2cebb110e6c5363327e486fb46561e59252295e033993c181`
- 契约版本：`M00-CONTRACT-v1`
- 阶段：P4 条件扩展（前置 M00/M01/M04/M06）
- 分支：`codex/predictive-roi-framework`

---

## 0. 状态总表（按类别，不写“全部完成”）

| 项 | 状态 |
| --- | --- |
| 模型池真实加载/编译/预热/解码、真实张量形状核对 | **已实现且已测**（`assets/yolov5.xml`、`assets/yolo11.xml`，OpenVINO CPU） |
| 档位选择、联合像素门槛、滞回与保持时间 | **已实现且已测**（合成 `PreparedVariant`，未加载假模型） |
| 真实 320×320 档位资产 | **缺资产** |
| 局部定位资产/预算/叠加门控、未就绪时保留原证据 | **已实现且已测** |
| 局部定位接入检测编排与坐标恢复端到端 | **缺资产 + 依赖未就绪**（无 8/9 值关键点模型；`refine` 尚无调用方，接入属 M00/M06） |
| 异步结果绑定校验（帧/流/变换/配置/几何/档位/截止时间） | **已实现且已测** |
| 异步执行器本身与结果绑定调用方 | **依赖未就绪**（不在本模块范围；`validate_async_result_binding` 目前无调用方） |
| 实际切档耗时字段 | **依赖未就绪**（`ResolutionDecision` 无耗时字段，需 M00 `interface.patch`） |
| 整车链路 / 实车表现 | **平台未验证** |

---

## 1. 实现范围

| 文件 | 类型 | 说明 |
| --- | --- | --- |
| `tasks/auto_aim/roi/resolution.cpp` | 新增 | `PreparedModelPool`、`validate_resolution_assets`、`estimate_projected_feature_scale`、`choose_roi_and_input` |
| `tasks/auto_aim/roi/async_binding.cpp` | 新增 | `validate_async_result_binding` |
| `tasks/auto_aim/observation/localizer.cpp` | 新增 | `PreparedKeypointLocalizer::prepare/refine`、`validate_localizer_assets` |

**没有改动任何公共头文件。** `interface.patch` 为空文件。

## 2. 关键决策与实现位置

### 2.1 模型池（真实 OpenVINO）

- `prepare` 只在初始化阶段 `read_model` → `compile_model` → 零输入预热；逐帧 `infer_and_decode` 只复用实例，
  **不 reshape、不重新编译**。
- 每档记录**真实**输入/输出张量形状：`PreparedVariant::actual_input_shape`、
  `actual_output_shapes`，并按 `output_layout_key` 选择 v5/v11 解码器。
- 接受静态单输入单输出、NCHW 或 NHWC（通道须为 3）；tensor 声明 NHWC u8 BGR，
  PrePostProcessor 负责 RGB/f32/255，避免重复归一化。
- 任一资产加载失败只影响该档，不污染其他档；失败不伪造 `compiled=true`。

### 2.2 输入档位选择

| 规则 | 实现 |
| --- | --- |
| 缺资产保持关闭 | `validate_resolution_assets` 要求每档已编译、已预热、解码已验证、张量形状匹配；否则 `invalid_configuration` |
| 全图兼容档 | `full_search_variant_key` 必须解析到一个真实的、已编译的 640×640 实例 |
| 逐帧不 reshape | `infer_and_decode` 校验图像尺寸、transform 网络尺寸与资产一致，否则返回空结果 |
| 联合像素条件 | 用**本帧预测几何**的固定支撑区域最短边 × 档位缩放 ≥ 配置的最小网络像素；函数对传入的任意（含已扩张）bounds 重新计算，扩张本身由 M08 负责 |
| 不用未来质量 | 上一轮质量只在 `observation_time <= image_time`、代次一致、未超过 `maximum_quality_age` 时使用，且**只能提高**门槛 |
| 保持时间/滞回 | `minimum_hold_time` 用真实图像时刻；同一代次内保持；向更小档位切换需 `switch_hysteresis_ratio` 余量 |
| 缺档位回全图 | 无满足条件的档位时选择真实 640 全图档，并在 reason 中记录投影缺失等明确原因 |

### 2.3 异步结果绑定

- 结果必须同时匹配：活跃流代次、job 自己的帧号、job 自己的 transform（crop/padding/scale/network size）、
  配置 revision、几何目录 revision、variant key、完成截止时间，以及有限的检测几何与稳定 ID。
- 旧的 `stream_epoch`/当前全局 ROI/新配置/新几何都不能被套到旧结果上。
- 没有实现异步执行器；本文件只做“已完成结果是否允许写回”的判定。这是接口声明的原范围。

### 2.4 可选局部定位

- 仅接受显式 `normalized` 或 `network_absolute` 关键点布局；未知布局拒绝。
- 输入/输出张量必须真实匹配：输入必须是声明的 NCHW/NHWC；输出必须是恰好 8 或 9 个值（4 点 + 可选置信度）。
- 保留 `observation_id`，在原图上恢复局部坐标，只在真实原图边界内接受；补边区输出直接拒绝。
- 只有全部候选都成功时才替换几何，并把批次定义切换为**局部模型自身**的权重/点义；
  任一失败则整批保留原证据并记录拒绝，避免“局部/检测混合批次”。
- 预算不足/未预热/未编译/未启用均明确拒绝，不制造定位成功。
- 与 `legacy_lightbar` 不可隐式叠加：同时启用时验证直接报错。

## 3. 真实命令与退出码

```bash
python3 dev/dependencies/run.py cmake -S tests/predictive_roi/implementation/m09 -B build/implementation-m09 -G Ninja
python3 dev/dependencies/run.py cmake --build build/implementation-m09 --parallel 2
python3 dev/dependencies/run.py ctest --test-dir build/implementation-m09 --output-on-failure
```

| 步骤 | 退出码 |
| --- | --- |
| configure | 0 |
| build | 0 |
| ctest | 0（4/4 通过） |
| ASan+UBSan ctest | 0（4/4 通过） |

本机 OpenVINO 2024.6 CPU 插件实际执行了 `assets/yolov5.xml` 与 `assets/yolo11.xml`
的编译、零输入预热和重复推理；输出形状分别核对为 `[1,25200,22]` 与 `[1,50,8400]`。
零输入解码只证明列布局/锚点条数与分支对应，不证明检测精度。

## 4. 测试与验收 ID

| 测试 | 断言 | 主责验收 ID |
| --- | --- | --- |
| `m09_resolution_tensor_decoder` | 39 | `g4_resolution_missing_assets_disabled`、`g4_resolution_tensor_decoder_shapes` |
| `m09_resolution_joint_pixels` | 33 | `g4_resolution_joint_pixels_hysteresis` |
| `m09_async_frame_asset_binding` | 18 | `g4_async_frame_asset_binding` |
| `m09_localizer_asset_and_budget_gate` | 28 | `g4_localizer_asset_and_budget_gate` |

`m09_resolution_joint_pixels` 另用 `Solver::reproject_armor_checked` 生成真实投影特征跨度，
并核对帧键、代次和关键点定义随结果传播。

## 5. 负向对照

| # | 植入缺陷 | 结果 |
| --- | --- | --- |
| A | `candidate.meets` 恒为 true（忽略网络像素门槛） | `m09_resolution_joint_pixels` 失败 4 项 |
| B | 去掉“活跃流代次”检查 | `m09_async_frame_asset_binding` 失败 1 项（迟到旧流结果被接受） |

两处均已还原，还原后 4/4 通过。

## 6. 明确未实现 / 受限项

| 项 | 状态 | 原因 |
| --- | --- | --- |
| 真实 320 兼容档位 | **缺资产** | 仓库只有 640 的 v5/v11；测试用**明确的合成 PreparedVariant** 验证选择逻辑，未加载假 320 模型 |
| 真实 320 张量/解码核对 | **未执行** | 无该模型，不能声称 320 已可用 |
| 局部定位端到端 | **缺资产** | 仓库无 8/9 值关键点输出模型；只验证了准备失败、资产/预算门控与未就绪时的保留行为 |
| 局部定位精化坐标恢复 | **未验证** | 依赖真实局部模型；代码路径已写，但没有可执行资产 |
| 异步执行器 | **未实现（不在本模块）** | 只交付结果绑定校验 |
| 硬件切档耗时/P95/P99 | **未执行** | 无目标硬件测量；OpenVINO CPU 编译/预热耗时不等于部署设备 |
| 完整整车链路 | **平台未验证** | 本机 macOS ARM 无 CAN/厂商 SDK/ROS2 |

### 320/局部模型的真实获取方式（最小要求）

1. 用同一训练权重导出真实的 320×320 v5/v11 IR，并在 `ModelVariantAsset` 中声明
   `input_size=320×320`、`semantic_weights_key`、`output_layout_key`；
2. 启动时由 `PreparedModelPool::prepare` 真实编译/预热，验证 `actual_output_shapes`
   与 v5 `[1,25200,22]` / v11 `[1,50,8400]` 或对应 320 网格一致；
3. 局部定位模型必须真实输出 4 个关键点（8/9 值），并声明归一化或网络绝对坐标布局；
4. 在独立数据上验证关键点误差后才允许启用 `calibrated_noise`/局部细化；
   本模块不提供也不伪造这些资产。

## 7. 需要 M00 集成的事项

1. `tasks/auto_aim/CMakeLists.txt` 需加入 `roi/resolution.cpp`、`roi/async_binding.cpp`、
   `observation/localizer.cpp`，见 `patches/build-integration.patch`（与 M08/M10 共用同一补丁）。
2. `PreparedModelPool` 需要真实的 OpenVINO 链接；原中央目标已链 `openvino::runtime`。
3. `SP_VISION_OPENVINO_DEVICE` 环境变量可覆盖设备，默认 `CPU`；不修改原配置语义。
4. **没有公共头文件变更**，`interface.patch` 为空。

## 8. 集成验证

中央 CMake 与顶层 `sp_vision` 构建的实测结果、补丁应用顺序、被排除的基线损坏源文件，
见 `../m08/INTEGRATION_CHECK.md`（M08/M09/M10 共用，含真实命令与退出码）。
核心结论：G4 五个源文件在中央源列表上下文内编译通过（退出码 0），
无重复符号、无新增未定义符号；**整车 `sp_vision` 目标未在本机构建**。

## 9. 接口缺口（交 M00 决策）

1. **切档耗时无落点。** `ResolutionDecision` 只有 `variant_key`/`network_size`/`reason`，
   没有耗时或切换时刻字段；`PreparedVariant::compilation_time`、`warmup_time` 已按真实
   测量写入（缺测量时保持 `nullopt`），但“本次切档花了多久”无法回传。
   若要上报，需要 M00 在 `resolution.hpp` 增加字段的 `interface.patch`。
   本模块**没有**把切档说成零成本。
2. **局部定位与异步绑定目前无调用方。** `PreparedKeypointLocalizer::refine` 和
   `validate_async_result_binding` 都只有测试调用；接入检测编排/执行器属于 M00/M06 范围。
   本模块只保证它们在被调用时行为正确。
3. **320 与局部模型资产的真实获取方式**见第 6 节；在此之前对应功能必须保持默认关闭，
   `validate_resolution_assets`/`validate_localizer_assets` 会拒绝启用。
