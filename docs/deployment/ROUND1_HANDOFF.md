# 另一台电脑接手：旧装甲与 Steam 格式塔

先读 [完整方案](ROUND1_LEGACY_GESTALT.md) 和 [验收表](ROUND1_ACCEPTANCE.md)。用户已确认 Steam 版格式塔；OS、Steam BuildID、桥接口与同机/跨机拓扑尚未确认。

## 已有与待实现

- 已有：C/R 同步处理、预测 ROI、时间与几何资格、观测关联、一次状态提交、日志/采样/回放基础；U 路径独立 YOLO 线程。
- 待实现：本仓库格式塔适配和无硬件依赖仿真入口、C/R 有界异步执行器、对应运行行为验收。
- 当前 `async_inference` 只对 U 生效；当前 `sentry` 构造真实 I/O，不是仿真程序。
- 几何/时间配置必须来自该游戏版本或明确的旧板兼容实验；review YAML 和合成夹具不能直接作为真实游戏资产。
- 本轮记录方案并发布既有改动，没有声称已运行 Steam、Windows、Intel GPU 或实车。

## 拷贝给接手模型的任务

```text
在当前电脑核查 sp_vision_advance 的工作区、AGENTS、Git 状态和发布 commit，保护已有改动。
阅读 docs/deployment/ROUND1_LEGACY_GESTALT.md、ROUND1_ACCEPTANCE.md 和场次模板。

先确认 Steam 游戏是否为格式塔系统（AppID 4007690）、实际 BuildID/分支与操作系统，
核对实际可用的图像/同帧姿态/相机投影/时钟/外控/射击反馈接口，确定同机或跨机。
候选 ChangeClock 桥只可作为版本锁定的 I/O 参考，不假设用户 Steam 包与其兼容，
不把第三方游戏仓库中的 NAS 路径、开发脚本或启动参数当成已经存在的资产。

先给接入核查结果，然后实现无真实硬件依赖的仿真入口及适配器，复用现有
YOLO、Solver、Tracker、Decider、Aimer、Shooter 与 C/R FrameProcessor。
首轮固定旧装甲权重和640输入，额外模型/G4/多摄关闭。
先通过 U0/C0/R0 同步回放/闭环，再实现有界 C/R 异步并增加 C1/R1。

正式滤波器只在一个线程提交；ROI与控制使用只读状态副本。
任务拥有自己的图像、FrameKey、姿态/时刻、ROI、FrameTransform、模型/标定/配置代次；
推理前后检查截止时间，乱序/重复/流切换/旧代次结果不回滚或重复更新状态。
不得将目标真值或预测角点当作检测/标注，不得将游戏结果写成实车验证。
每个阶段按验收表提供实际命令、输出、失败与缺失条件，不以编译通过替代运行验收。

缺接口时先完成不依赖该接口的工作，并明确询问最少的必要信息。
本次交接不授权自动发布后续代码或改动游戏账户/购买设置；后续发布另依用户指令。
```

## 最先保存的交接信息

1. `git rev-parse HEAD`、`git status --short --branch`。
2. Steam 游戏名称/AppID、BuildID/分支、OS、计算/图形设备与驱动。
3. 仿真与视觉是否同机；跨机时的传输方式、带宽与时基依据。
4. 相机帧/姿态/投影的同帧证据，以及控制/实际出膛反馈语义。
5. 填写 [场次模板](round1_session.template.json)，未确认字段保留 null；运行状态不能手改为通过。
