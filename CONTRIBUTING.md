# 协作接手与提交约定

先读 docs/HANDOFF.md，跑通 docs/BUILD_AND_TEST.md 的离线测试，再改自己负责的模块。main 保存已集成的源码；从 main 开功能分支并提交 PR。

```bash
git clone https://github.com/Muel-Cassini/sp_vision_advance.git
cd sp_vision_advance
git switch -c feature/your-change
```

PR 说明应写清具体问题、行为变化、触及模块、实际执行的命令/结果，以及没有执行的验证。时间映射、几何定义、Q/R、输入档位和 ROI 策略尽量一次只改变一个实验因素；记录权重、标定、拍摄场次和参数版本。

共享契约是 core/frame.hpp、core/estimate.hpp、core/transaction.hpp、observation/types.hpp 与运行时接口。修改它们时同步检查调用方与编译目标；新增 .cpp 需要加入生产与离线 CMake 源列表。12 月 9 日完整回归为 132 项注册，当前唯一明确跳过项不能改成空测试或假通过。部署与仿真新增验收另见 [首轮验收表](docs/deployment/ROUND1_ACCEPTANCE.md)。

保持以下语义：

- ROI 在副本上预测，不提前推进正式 Tracker；同帧至多一次正式事务，初始化观测不重复更新。
- FrameKey、图像时刻、状态时刻、真实观测时刻和目标代次各自保留；错帧与非法变换不能借当前元数据变成合法来源。
- 不把预测点当作检测，不把检测置信度当作定位方差，不把模型输出或跟踪结果当作真值。
- 未知几何只检测；缺 ROI 支撑与 PnP 几何未知分开处理。实车参数必须有自己的依据。
- 正常同帧校准正例必须保留；异常输入可以回退原 R 或隔离观测，不能一律拒绝来掩盖问题。

不要上传 .deps、build、录像/样本、个人配置、账号凭据或设备私钥。个人配置放 configs/local/，实验原始数据放忽略的 records/，PR 提供不含原始敏感数据的清单与统计。

历史冻结文档和 SOURCE_SNAPSHOT 用于可追溯性；不要改写其哈希来让历史验收通过。历史模块补丁已集成，不应再次应用。当前导入快照记录在 SOURCE_PROVENANCE.json，它是首发版本的来源记录，后续 PR 不应伪装成同一个导入快照。

GitHub Actions 的 source-integrity 工作流仅做标准库脚本、文档链接和冻结夹具校验；算法测试、录像和硬件验收分别提供证据。
