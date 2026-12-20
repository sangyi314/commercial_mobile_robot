# Phase 2 整体交付报告

当前交付覆盖 P2-01 至 P2-05 的估计、检测、跟踪、预测与软件集成。正式状态由各门适用的测试、独立数据和用户审批证据共同决定。

| 模块 | 正常数据路径 |
|---|---|
| P2-01 | 轮端和 IMU 经固定外参、幅值和时间校验进入 `robot_localization`。输出局部融合里程计。 |
| P2-02 | 原始扫描与同一作用域的融合位姿配对，逐束变换、点距聚类、质心及量测协方差。 |
| P2-03 | 用 CV/KF 在检测时刻更新，关联受统计与物理两道门约束，生命周期和滑行控制短时缺测。 |
| P2-04 | 现有跟踪节点在同 Header 发布预测，单个输出含末次观测年龄、有效截止、7 点均值与协方差。 |
| P2-05 | 原 Runner 管 Gazebo、Gate 和 MCAP。ROS 独立消费者校验数学与时序，临时场景的独立真值由 Gazebo 通道采集。 |

### 源码与运行层

Git 基础 HEAD `a4adc0e7c679b26d7977cb65d586333a049f7ab8`。统一证据根为 `/home/robot/cmr-p2-validation-KnOMn2`。每次构建各有 `source-id.txt`、`source-files.json` 与 overlay readback。原版本、失败和真实录包独立保留。运行配置采用 `cmr.p2/2.1` 数据合同，旧检测流仅在匹配的历史 ROS 包中解码。

原精简版 4,254 行口径包含 2,656 行 C++ 与 1,598 行 Launch/离线工具。本轮 C++ 主要增加 CV 预测入口、串行快照发布和消息封装。独立评价、真值转换、采集、审计都在试验或离线工具中。只读 ROS 探针是一个可选进程，现有跟踪仍是唯一轨迹状态所有者。新增三个消息共九个非模板字段。具体统计证据随本轮快照一起归档。

### 验证和目前限制

- 仿真、冻结检测和真实扫描层分别记录。两种 Gazebo 轮端配速能支持的 P1 条件各自检查。334 Hz 完成了 60 s 双目标感知窗口和同帧预测审计，随后任务交接拒绝。100 Hz 先前 Shadow 线已经实测完成。
- 冻结输入上的前后两种 P2-03 内核，对同样的可见样本得出相同的 5,513/5,715 遮挡匹配。此前较低匹配数出现在重新检测后，现有证据还不足以拆分检测数学、到达时序和局部协方差的贡献。
- 可用率、覆盖和误差椭圆面积需一起阅读。旧 P202 单目标横穿的三袋复测中保留了不可用的完整结果。开发数据与正式留出条件分别入档。
- Canonical Python 521 通过、4 项已知旧失败、7 项跳过。失败仍落在同一 P0 冻结脚本身份和旧布局路径。原参数和断言保留。其它 P1 纯库、E/D 和 L2 见实际证据与状态。
- P2 的输出只供感知和未来 P3 的只读接入。`odom` 标识、真实观测年龄、有效期和空数组语义见[数据合同](data_contract.md)。模型仍未建立跨地图或实体运动可用域。

### 文档索引

- [开源复用](open_source_reuse_report.md)与[源码学习指南](phase2_source_code_learning_guide.md)。
- [P2-04 开发与验证](p2-04_development_and_validation.md)及 [G04 状态](G04-status.json)。
- [P2-05 开发与验证](p2-05_development_and_validation.md)及 [G05 状态](G05-status.json)。
- [硬件盘点](hardware_inventory.md)、[硬件接口合同](hardware_contract.md)和 [v0.3 候选](v0.3_candidate.md)。


### 当轮冻结候选与汇总

构建快照为 `/home/robot/cmr-p2-validation-KnOMn2/release-20261212-r3`，清单摘要为 `8e2ed2364b6a7e9b9644f314b77e6a8fb593580e59058c8b1d830989a6cf56f4`。当前 Runner 矩阵在 `/home/robot/cmr-p2-validation-KnOMn2/resume-20261212/release-native-r3`。固定快照的 100 Hz 横穿、35 项 colcon CTest、19 项隔离 ROS、录包配对和两项定点回归已取得结果。实测数值、参数读回、交接首败与原用例根在 [P2-05 开发与验证](p2-05_development_and_validation.md)。

G01 历史结论仍由原快照承载。受控接管和回退用当前源码、100 Hz 标定与 Runner 独立留证。G02 有此前冻结扫描复验。G03 还缺当前版正式 E1/E2 与本人复核，G04、G05 未放行。G05 的真实传感器离线门为 PARTIAL，实体运动门为 BLOCKED。前置、采集、评估和软件矩阵的具体进度见状态 JSON。


当前实测已暂停并保存 [P2-05 结果与首败](p2-05_development_and_validation.md)。短矩阵首败回合的定点输入已完成只读预检，封包以及完成和待复验的采集窗口均已归档。Ubuntu 恢复入口为 `/home/robot/commercial_mobile_robot/evidence/p2/p2-04-05/p204205_20261212_resume/PAUSE.md`。
