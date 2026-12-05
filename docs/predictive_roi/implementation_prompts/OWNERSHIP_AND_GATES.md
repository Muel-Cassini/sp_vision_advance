# 文件归属、契约接缝与验收出口

## 文件所有权

M00拥有所有公共.hpp、中央CMake、原入口接入、运行配置和测试注册。
非M00可以在自己的副本试用共享接口补丁，但交付单列interface.patch，不直接合入共享主目录。
以下实现文件每个只有一个owner；各自还可新增tests/predictive_roi/implementation/<id>/和deliverables/predictive_roi/<id>/。

| 模块 | 实现文件 |
| --- | --- |
| M00 | `tasks/auto_aim/runtime/configuration.cpp`、`tasks/auto_aim/roi/config.cpp` |
| M01 | `tasks/auto_aim/core/estimate.cpp`、`tasks/auto_aim/core/transaction.cpp`、`tasks/auto_aim/target.cpp`、`tasks/auto_aim/target_transactions.cpp` |
| M02 | `io/frame_delivery.cpp`、`io/pose_history.cpp`、`io/cboard.cpp`、`tasks/auto_aim/core/time_alignment.cpp` |
| M03 | `tasks/auto_aim/roi/transform.cpp`、`tasks/auto_aim/roi/network.cpp`、`tasks/auto_aim/yolo.cpp`、`tasks/auto_aim/yolos/yolov5.cpp`、`tasks/auto_aim/yolos/yolo11.cpp`、`tasks/auto_aim/armor.cpp` |
| M04 | `tasks/auto_aim/core/geometry.cpp`、`tasks/auto_aim/observation/geometry_resolver.cpp`、`tasks/auto_aim/solver.cpp` |
| M05 | `tasks/auto_aim/observation/association.cpp`、`tasks/auto_aim/observation/initialization.cpp`、`tasks/auto_aim/tracker.cpp` |
| M06 | `tasks/auto_aim/roi/snapshot.cpp`、`tasks/auto_aim/roi/predictor.cpp`、`tasks/auto_aim/roi/scheduler.cpp`、`tasks/auto_aim/roi/pipeline.cpp`、`tasks/auto_aim/runtime/frame_processor.cpp`、`tasks/auto_aim/runtime/control.cpp`、`tasks/auto_aim/aimer.cpp` |
| M07 | `tasks/auto_aim/roi/debug.cpp`、`tasks/auto_aim/data/session.cpp`、`tasks/auto_aim/evaluation/replay.cpp` |
| M08 | `tasks/auto_aim/roi/uncertainty.cpp` |
| M09 | `tasks/auto_aim/roi/resolution.cpp`、`tasks/auto_aim/roi/async_binding.cpp`、`tasks/auto_aim/observation/localizer.cpp` |
| M10 | `tasks/auto_aim/observation/quality.cpp` |
| R00 | 生产文件只读；自己的对抗测试和审查报告 |

M00的额外共享权限不意味着代写所有模块。它负责配置/构建/入口和契约修订，并集成各owner交付。
原tasks/auto_aim/CMakeLists.txt显式列源文件，新增.cpp不自动编译；每个模块提交build-integration.patch。
m03的roi/network.cpp不实现异步绑定函数，后者归m09的roi/async_binding.cpp，避免重复定义。

## M00在分发前必须收口

- current working tree包含未跟踪V4头文件；冻结清单不是git HEAD。依赖模块补丁另记版本/哈希。
- Target纯运动、纯观测h/H、private提交和Tracker间的代码分层；不复制数值方程，也不引入生产桩打断依赖。
- candidate.state_time为本帧，但纯预测保留旧source_frame；提交后才更新来源/revision。初始化新代次与重置互斥规则明确。
- 未知几何/时间的仅检测模式可运行；仅缺ROI支撑允许合法PnP；未知另一候选不清目标。
- 修正后的真实角点如何从const证据接口和Armor输出一致回到ObservationBatch，不允许const_cast。
- Aimer转速[8]误用及负高速不对称的C接缝；不能修改公共原函数后还声称U原样。
- NoiseCalibrationAsset缺实际数值模型payload、姿态6维误差的坐标/扰动顺序、档位和局部模型的实际解码映射；缺什么就门控什么。
- 可选G4未构建时的PImpl/符号链接隔离；core二进制真正可链接，不以空算法代替不可用功能。
- 从头文件层切开CAN/相机/ROS2和纯算法依赖。保留真实Linux接入，不在macOS假装可运行硬件SDK。

契约修改由M00发版本，模块在原snapshot加批准依赖补丁的基线上继续；不要无限等待用户决定可由源码确定的实现细节。

## 阶段出口

| 出口 | 必须拿到的证据 |
| --- | --- |
| P0 bootstrap | V4脏工作区冻结副本、接口决策、唯一文件归属、实际可链接/可运行的模块测试构建入口 |
| 数学/时间/检测/PnP基础 | 独立参考、负例、数值/所有权/时间语义测试；仅编译的部分明确标注 |
| C修正全图 | 真实模块合成闭环：初值单消费、多解一对一、事务唯一、拒绝不续期、坏帧无旧反馈/控制 |
| R固定输入 | 与C只差视图；逆变换、查询无副作用、旋转切换/漏检/过期/重捕获和周期全图单次预算 |
| G4条件扩展 | C/R先通过；真实资产/误差依据/预热与额外预算到位，缺资产保持关闭并有门控/回退测试 |
| 录像/硬件/实车 | 按独立场次和真实标签/设备报告；不能把合成、零输入或本机编译提升为这些级别 |

## 验收ID的推进

TEST_OWNERSHIP.json保存53个原始ID，每项一个主责实现模块，R00复核所有。
模块不可批量删除Skipped。M00收到真实测试/退出码后，在中央注册用实际测试替换对应待实现项。
仍未实现或缺设备的项保留明确状态；不能把Skipped变成echo PASS。
新增有价值测试可以额外登记，但不得覆盖或遗忘原53项。

## 合并与回归

1. 对照change_manifest的snapshot、依赖、before/after hash核对补丁；不匹配先查重叠修改，不能强制覆盖。
2. 新文件和原.cpp修改分别检查；共享头/构建/配置补丁先dry-run，再由M00应用。
3. 跑模块测试和被改变契约的相关回归；核心闭环最终用真实依赖，测试替身结果不升级。
4. 不改权重/标定来掩盖代码失败，不做未经请求的全局依赖升级，不自动提交/推送或部署。

