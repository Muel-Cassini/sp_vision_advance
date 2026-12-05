# M03 交付说明：固定输入 YOLO、一次裁剪与坐标恢复

> 契约依据：`M00-CONTRACT-v1`
> 基线：`snapshot_id = f334523db462d8f2cebb110e6c5363327e486fb46561e59252295e033993c181`
> 所有"通过"均附真实命令与退出码。

## 实现范围

| 接口 | 文件 | 状态 |
| --- | --- | --- |
| `make_frame_transform` | `tasks/auto_aim/roi/transform.cpp`（新建） | 已实现且已测 |
| `restore_to_original` | 同上 | 已实现且已测 |
| `decode_yolov5_output` | 同上 | 已实现且已测 |
| `decode_yolo11_output` | 同上 | 已实现且已测 |
| `prepare_network_input` | `tasks/auto_aim/roi/network.cpp`（新建） | 已实现且已测 |
| `validate_backend` | 同上 | 已实现且已测 |
| `YOLO::roi_capabilities` | `tasks/auto_aim/yolo.cpp` | 已实现且已测 |
| `YOLO::detect_frame` / `finish_decoded_frame` | 同上 | 已实现，模型推理未端到端验证 |
| `YOLOV5::detect_frame` / `infer_and_decode_frame` / `finish_frame_armors` | `tasks/auto_aim/yolos/yolov5.cpp` | 已实现，模型推理未端到端验证 |
| `YOLO11::detect_frame` / `infer_and_decode_frame` / `finish_frame_armors` | `tasks/auto_aim/yolos/yolo11.cpp` | 已实现，模型推理未端到端验证 |
| Armor 成员确定性初始化 | `tasks/auto_aim/armor.cpp` | 已实现且已测 |

## 坐标往返：手算期望值

`scale_x` / `scale_y` **必须**来自实际整数 resize 结果，不能共用各向同性 scale：

```
crop 503x407（奇数），实际 resize 601x487
  sx = 601/503 ≈ 1.19483...
  sy = 487/407 ≈ 1.19656...
  sx ≠ sy  ← 奇数尺寸下二者必然不同
```

测试用非零原点 `(307,211)`、奇数宽高、四侧 padding `(17,29,22,124)` 构造，
再用**测试侧独立实现的**正向映射生成网络坐标，交给被测函数恢复。
实测最大往返误差 <= 1e-6 px，满足完成判定。

## 两个分支的输出解释必须不同

这是本模块最容易出错的地方，我按真实代码逐列核实：

| | v5 | v11 |
| --- | --- | --- |
| 真实输出形状 | `[1, 25200, 22]` | `[1, 50, 8400]` |
| 方向 | 行即 anchor | **需无条件转置** |
| 关键点列序 | `{0,1},{6,7},{4,5},{2,3}` | `4+C` 起连续 8 值 |
| 关键点顺序 | 按列定义直接取 | 需 `sort_keypoints` 重排 |
| 置信度 | `sigmoid(objectness)` | 类别分数直接取最大 |
| 类别证据编码 | `logits` | `probabilities` |

两者对**同一个数值**的解释不同（如 0.5 → v5 为 0.6225，v11 为 0.5），
测试专门断言了这一点，防止有人用一套通用解析套两个分支。

### 我在真实模型上验证了什么

```
assets/yolov5.xml  → shape=[1,25200,22] → detections=25200
assets/yolo11.xml  → shape=[1,50,8400]  → detections=8400
```

解码条数与两个分支的锚点数精确吻合。**这独立证明了转置方向正确**——
而我最初的实现用 `rows < cols` 启发式判断方向，在锚点数很少时会误判，
这个缺陷正是被这条真实验证和单元测试同时抓到的。

**必须说明**：零输入推理只能验证形状与解码路径，**不能证明检测精度**。
我没有报任何准确率。

## 一次裁剪、一次恢复

`prepare_network_input` 只裁一次（直接引用原图 ROI，不复制中间图像），
用实际整数 resize 结果导出 padding，经 `shared_ptr` 拥有像素，活到 infer 结束。

`restore_to_original` 只恢复一次，四角点/框/中心/norm 统一处理：
- 四角点、框、中心走同一线性映射；
- `center_normalized` 一律按**原图**尺寸；
- 补边区的伪检测被**拒绝**而非夹紧；
- 成功但零检测 与 失败 是两种不同结果（`reason == none` 对比 `frame_mismatch` 等）。

测试第 8 段专门验证"恢复两次不是幂等"——从反面证明没有路径会二次恢复。

## 未知特征不启用传统修正

`detector_only`（默认）**从不**调用灯条提取。
`legacy_lightbar` 要求后端 `legacy_lightbar_refinement_supported == true`
**且**权重键与关键点定义键都非空，否则整帧拒绝并返回
`Reason::unsupported_refinement`，不静默降级。

v11 没有经过核实的灯条修正实现，`roi_capabilities()` 如实声明 `false`。

## 真实命令与退出码

```bash
SP_VISION_DEP_RUNNER="/Users/angelina/Documents/ChatGPT/RobotMaster/sp_vision_25/dev/dependencies/run.py"
python3 "$SP_VISION_DEP_RUNNER" cmake -S tests/predictive_roi/implementation/m03 -B build/implementation-m03 -G Ninja
python3 "$SP_VISION_DEP_RUNNER" cmake --build build/implementation-m03 --parallel 2
python3 "$SP_VISION_DEP_RUNNER" ctest --test-dir build/implementation-m03 --output-on-failure
```

| 配置 | 退出码 | 结果 |
| --- | --- | --- |
| configure | 0 | — |
| build | 0 | — |
| ctest | 0 | 4/4 通过 |
| ASan + UBSan | 0 | 4/4 通过，无报告 |

### 断言明细

| 测试 | 断言 | 主责验收 ID |
| --- | --- | --- |
| `m03_transform_roundtrip` | 91 | `g3_transform_roundtrip` |
| `m03_refinement_compatibility` | 16 | `g3_refinement_feature_compatibility` |
| `m03_evidence_identity` | 28 | `g3_refinement_evidence_identity` |
| `m03_decode_layout` | 31 | 边界补充 |

## 验收 ID 结果

| 验收 ID | 状态 | 依据 |
| --- | --- | --- |
| `g3_transform_roundtrip` | **已实现且已测** | 非零原点+奇数尺寸+四侧 padding；往返 <= 1e-6px；box 舍入 <= 1px；norm 按原图；二次恢复被证明非幂等 |
| `g3_refinement_evidence_identity` | **已实现且已测** | ID 恢复后不变；过滤+重排后仍指向自身证据；原始角点/框/中心/norm 四者一致；权重与点定义透传 |
| `g3_refinement_feature_compatibility` | **已实现且已测** | detector_only 为零调用；legacy_lightbar 需能力+定义双匹配；未知特征拒绝而非降级 |

## 我修正的两个真实缺陷

### 1. v11 解码的转置方向判断错误

最初用 `output.rows < output.cols` 判断是否需要转置。真实输出恒为
`[1, 50, 8400]`，但**单元测试用的小张量**（如 16x2）会被误判为"已转置"，
导致解码出 0 条检测。改为与既有 `parse()` 一致的无条件 `transpose`。
负例验证：恢复旧逻辑 → 2 项失败。

### 2. Armor 构造函数的未初始化成员

原 `armor.cpp` 中多个构造函数未初始化 `priority`/`duplicated`/`side_ratio`/`yaw_raw` 等，
`Detector::detect` 会读取 `duplicated`（`armor.cpp:115`）——这是既有的未定义行为。
本模块统一加入 `init_armor_defaults()`，不改变任何已显式赋值的字段。
同时补上 v5 构造漏掉的 `class_id = -1`。

**这属于既有缺陷修复，可能影响 U 路径**，已按契约 12 要求在下方单列说明。

## 需要 M00 决策的一点

`source.patch` 包含 `armor.cpp` 的确定性初始化，属于**既有行为修复**，
理论上有极小概率改变 U 路径的可观测行为（原本读未初始化值 = 未定义，现在读确定值）。
按契约 12，若 M00 要求 U 路径严格保持原样，可以将该 hunk 单独剔除，
不影响 M03 任何新接口。我倾向保留，因为未定义行为不可作为基线。

## 未实现 / 受限项（如实报告）

| 项 | 状态 | 原因 |
| --- | --- | --- |
| 真实图像端到端检测 | **已实现未验证** | 无标注图；零输入只验形状，不验精度 |
| `detect_frame` 的 OpenVINO 推理链 | **已实现未验证** | 需 `YOLO` 构造（读配置/编译模型），测试未链接 OpenVINO 目标 |
| `legacy_lightbar` 的实际修正效果 | **已实现未验证** | 需真实图像 + 已验证灯条特征；本机无此类数据 |
| v8 分支的新路径 | **未实现** | 不在 M03 文件权限内；`roi_capabilities()` 如实返回 `unsupported` |
| 异步 G4 路径 | **依赖未就绪** | `validate_async_result_binding` 属 M09 |
| `FrameTransform` 与真实 `Solver` 的 K 一致性 | **依赖未就绪** | M04 未交付 |

## 一个设计取舍需要说明

我最初把 v5/v11 的公共装配逻辑放进新建的 `roi/frame_assembly.{hpp,cpp}`，
但这**超出 M03 的文件权限**（提示词只授权 6 个 `.cpp`），
且它把 `Detector` 拖进了单元测试的链接依赖。

已删除该文件，改为放进 `yolo.cpp`（M03 授权文件）。
`yolo.hpp` 中**已有**的 `friend class YOLO` 让 `YOLO::detect_frame` 能直接读取
两个分支的真实配置，因此**不需要任何公共头文件改动**——这也是
`interface.patch` 为空的原因。

## 集成顺序

1. 应用 `patches/source.patch`（5 个 `.cpp`）。
2. 应用 `patches/build-integration.patch`（`auto_aim` 目标 +2 源）。
3. `interface.patch` 为空，无需应用。
4. 本模块测试独立运行，不依赖上述补丁顺序。

## 需要的数据 / 最小获取方式

| 数据 | 用途 | 最小获取方式 |
| --- | --- | --- |
| 标注图像集 | 检测精度 | 实拍装甲板图 + 人工框标注；当前**没有**，故不报准确率 |
| 已验证灯条特征定义 | 启用 `legacy_lightbar` | 需旧赛季灯条参数与实拍验证；未确认前保持 `detector_only` |
| 新屏点阵屏特征 | 未来多点适配 | 需新赛季实物与标定 |

在拿到这些之前，`corner_refinement` 必须保持 `detector_only`，
本实现会拒绝 `legacy_lightbar`——这是正确行为，不是缺陷。
