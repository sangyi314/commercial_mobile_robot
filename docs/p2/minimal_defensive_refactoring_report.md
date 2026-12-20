# CMR Phase 2 极简重构报告

2026 年 12 月 11 日，北京时间。

本轮覆盖 P2-01 至 P2-05。P2-01、P2-02、P2-03 已接入同一份数据合同和启动链。P2-04 与 P2-05 已更新任务书、接口和验收设计，算法实施留到对应阶段。

## 第一轮与第二轮

第一轮把高频 Graph 查询移至定时检查，减少同一批数据的处理开销。当时所统计的改动文件有效行由 964 增至 1,028，估计进程仍处理激光、地图、TF 权属、共享 Context 与恢复窗口。

第二轮先将状态估计收回到 wheel/IMU/EKF，再将归档中已实现的检测与跟踪直接迁入主线。生产链路只传递有算法用途的位置、范围、协方差、时间与生命周期。Stage 级 ID 认证、重复版本与 Epoch、心跳重置、UUID 和追溯字符串停止进入感知 ROS 数据。定义和逐字段的实际生产者、消费者见[数据合同](data_contract.md)。原 `cmr.p2/1.1` 袋由对应的冻结接口解释。

## 模块边界

| 模块 | 实际运行路径 |
|---|---|
| 状态估计 | 轮与 IMU 各走直接回调。时钟尚未到达时每路最多等待五帧、20 ms。已验证的相对安装与协方差适配后送 EKF。接管额外观察关键子边，异常时结束受控运行。 |
| 激光检测 | 验证扫描时序与量程。逐束经 TF2 投影到局部 odom，聚类并计算质心、范围和 R。在已核验静态对齐时使用地图判断背景。没有对应证据时保持 UNKNOWN。 |
| 多目标跟踪 | 直接由检测回调调用 CV/KF、平方 Mahalanobis 与全局关联。发布预测副本并维护原确认窗口、遮挡与重捕获规则。已公布到期的身份不能被迟到观测恢复。 |
| 预测与集成 | 使用统一的 odom、时戳、track_id、P、观测年龄和有效期设计预测接口。P2-05 的集成、替代传感器和实体分级保留实际证据要求。 |

P2-02 直接用校验后的估计和固定外参写入官方 TF2 Buffer。公共 TF 没有写入这条数学链。直接订阅公共 TF 再旁路报警存在入缓存与报警的顺序问题。额外中继一个私有 TF 话题可隔离来源，但会发送一份已由里程计提供的位姿。官方 Buffer 可用本轮权威的里程计做内插，保存首末有效样本，回放切段由启动组负责。20 ms 限制扫描未来戳，75 ms 是等待 30 Hz EKF 后样本的独立 steady 上限，扫描年龄上限仍为 300 ms。 [ROS 2 Jazzy TF2 Buffer](https://github.com/ros2/geometry2/blob/jazzy/tf2/include/tf2/buffer_core.hpp)

量测 R 保留同批激光共同的自车位姿误差项，保留 Joseph 更新、PSD/PD、物理速度与关联歧义检查。目标范围在重捕获和合并判据中有直接用途。完整空扫描与无扫描由不同输入行为表达。有效地图背景目前需要固定对齐及误差预算，在线重定位地图的使用域等有相应真实证据后再扩大。

## 复杂度

基线取集合齐全的旧 P2-03 冻结 `attempt-005`。上一轮主工作区只有估计模块，另列作局部对照。有效行排除空白和独立注释。状态字段按 C++ 成员声明统计，数组与容器为单个字段。消息常量不计入字段数。

| 指标 | 旧三段流水线 | 上一轮仅 P2-01 | 新三段流水线 |
|---|---:|---:|---:|
| C++ 运行库和适配器有效行 | 5,150 | 558 | 2,656 |
| Launch 与 P2 Python 工具有效行 | 3,829 | 1,392 | 1,598 |
| 合计 | 8,979 | 1,950 | 4,254 |
| C++ 类／结构体 | 10／51 | 1／3 | 9／39 |
| 模板定义 | 9 | 1 | 7 |
| C++ 成员声明 | 418 | 39 | 218 |
| P2 消息字段 | 76 | 0 | 14 |
| 估计／检测／跟踪节点有效行 | 768／985／742 | 379／—／— | 380／306／101 |

与完整旧流水线相比，Python 加 C++ 有效行减少 52.6%。估计节点物理行数为 411，仍需保留上游来源与时间水位、两路固定外参和协方差的适配入口、输入时间记录、EKF 输出检查与接管边冲突监测。检测只缓存一帧待变换扫描和有界位姿。5 Hz 瞬时扫描每帧一次固定扫描链查询以及一次估计原点查询，滚动扫描对有效束追加时间查询。跟踪在批次内完成数学更新，20 Hz 定时回调只发布状态与收回到期轨迹，运行时日志无需逐帧写入。

## 快照

HEAD 为 `a4adc0e7c679b26d7977cb65d586333a049f7ab8`。构建快照的源码清单 SHA-256 为 `f1c9ca1deb71020f8c41ec776d0bc3e558165af366db2e78d7abec120ea5a59e`，Runner 代码 SHA-256 为 `d02955a01664fb2a881691c98cc27c9004db138aed004910afd61100e0a7915e`。源码先于运行冻结，构建、ROS overlay、安装后的节点和 launch 均绑定到 `release2/repo`。主工作区增量应用的 53 个路径和后续 1 项离线审计修复分别保存在 `live-preapply/changes.json` 与 `live-audit-preapply/changes.json`，原 HEAD、暂存区和每个待改文件都做了读回检查。源码和验收证据分别记录版本。

## 实测结果

| 项目 | 实测 |
|---|---|
| 构建与数学 | 七包 Release 构建，30/30 纯库 CTest，输入转换 CTest 通过。Joseph、CV 半群、PSD、NIS 及一对一穷举通过。相同 C++ 字节的 ASan 与 UBSan 各 30/30。 |
| ROS 隔离 | 14/14。包含时钟与 TF 异步、公开冲突、实际逐束质心、掉流、跨节点年龄、到期重现、时钟回退与整组退出。 |
| P1 接管前置 | PASS。注册 CTest 66 项，隔离执行与配送关键案例 10/10。首败与定点复验分开保留。 |
| P2-01 冻结 bag | 时间、坐标与异常回放通过，日志见初次完整验证的 `release/estimation-bag-audit`。 |
| G02 原始录包重放 | 4,500 帧。1、2、4 m 各 1,500 帧，冻结的 POTENTIAL_DYNAMIC 召回率和精确率均为 100%。UNKNOWN 全量单列。 |
| G03 交叉原包 | 3,000 帧，3,000 个检测批。跟踪位置匹配 5,409/5,630，ID 切换 10。可消费速度最高 2.473 m/s，完全不可见观察 124 次，旧 ID 误更新 0 次。 |
| G03 遮挡原包 | 3,000 帧，3,000 个检测批。跟踪位置匹配 5,169/5,715，ID 切换 22。可消费速度最高 2.584 m/s，完全不可见观察 285 次，旧 ID 误更新 0 次。 |
| 单核纯库 p99 | 检测 4096 束 0.554–0.585 ms，跟踪 10 目标 0.037–0.074 ms，64 目标 1.114–1.155 ms。检测和 10 目标分别低于 10/5 ms 判据。 |
| 全仓默认 Python 回归 | `4 failed, 516 passed, 6 skipped, 47 deselected, 3 warnings in 41.39s`。日志为 `release2/python-canonical-final/pytest.log`。 |
| Gazebo Shadow | PASS，Runner 退出 0，独立评估退出 0。 融合输出 1,801 样本，最大间隔 42 ms。 关键边唯一写者为 `execution_bridge`，感知 bag 审计 PASS。 |
| Gazebo Replacement | PASS，Runner 退出 0，独立评估退出 0。 融合输出 895 样本，最大间隔 39 ms。 独立真值的出程末端误差 63.5 mm、0.0938 rad。 关键边唯一写者为 `sensor_health`，感知 bag 审计 PASS。 1,995/1,995 个估计时戳的 TF 位姿相等。 |
| Gazebo 回退 | PASS，Runner 退出 0，独立评估退出 0。 融合输出 1,803 样本，最大间隔 42 ms。 关键边唯一写者为 `execution_bridge`，感知 bag 审计 PASS。 |

## 首败与适用边界

334 Hz 侧滑模型在冻结来源与留出报告上核验通过，运行参数读回融合了侧向轮速。首轮 Gazebo 静止后，Runner 的独立证据已满足 A/B/D，C 收到确认仍未知。Mission 的 `arrival_until` 为 198,944 ms，拒绝记录的 `last_now` 为 202,106 ms，到达资格至少已失效 3,162 ms。停稳证据在同一个 tick 仍有 198 ms 有效期。交接校验因此返回 `EVIDENCE_UNQUALIFIED`。观测同时出现大量无法以车体样本包围轮端窗口的报告，记录尚不能将问题归因到单一 CPU 或调度原因。原袋和同 mission_id 的 DB、停止记录保存在 `release/gazebo/shadow/first-rejection.json` 所列路径。

100 Hz 对照首轮完成任务并生成有效袋，但背景启动继承了忽略 SIGINT，导航、定位、记录与估计组发生强制退出。将试验启动命令恢复为默认 SIGINT 后，沿原 Runner 的清理判据复验，源码和阈值相同。首败在 `release/gazebo-100hz/shadow`，信号 A/B 在 `release/runner-sigint-ab.log`。

100 Hz 的第二轮已正常退出，bag 审计却只接受了 984 ms。原始 MCAP 的 85.332 s 和 85.344 s TF 已存入袋，它们到达时按袋顺序已读出的 clock 各落后 3 ms。修改 `tools/delivery/inspect_delivery_bag.py`，在实际 clock 到达时复查缓存变换，同袋 A/B 得到 1,008 ms 窗口及两个有效到达记录。两条原始时间线和旧审计保留，1 秒连续观测和原误差阈值继续适用。

P1 隔离首轮的 D01/D03/D04 在窗口内遇到 Gate 状态超龄。D03 有 158.6 ms 输入发送间隔和 170 ms Gate 发布间隔，说明等待出现在消息源与 Gate 执行期间。限制定点试验的 CPU 调度范围后，D03/D10 的 Gate 状态最大接收间隔为 22.0/24.9 ms。现有数据不能确认造成原停顿的宿主机具体活动。

新跟踪的遮挡回放匹配 5,169 次。同输入的旧正式记录为 5,497 次，两轮的发布参考时刻和回放调度不同。新回放的 285 次完全不可见观察中旧身份误更新为 0，正式 G03 仍需在新接口上运行规定的现场矩阵并完成本人审查。

全仓 Python 的四项冻结动态入口继续复现旧基线失败。主要原因是冻结脚本哈希与已迁移的 `tools/navigation/nav_goal.py` 差异，以及旧 `tools/batch_core.py` 引用缺失。完整 Python 结果与关键 P1 接管资料都保留，正式 G01、G02、G03 依据各自门槛。

同一源码及 100 Hz 已标定模型的 Shadow、Replacement 和回退已通过相应的定点验证。回退在新 Runner 中恢复原桥发布。334 Hz 模型的交接阻塞仍见其原始记录。正式 G01 完整运动与资源矩阵本轮未重做，历史结论按其自身快照使用。

本轮仅完成 P2-04、P2-05 的计划、接口与验收修订。实体资格依据原分级流程。

- Shadow 原始运行 `/home/robot/commercial_mobile_robot/evidence/missions/p104_20261103_g01d_d9362f9e8f07`。
- Replacement 原始运行 `/home/robot/commercial_mobile_robot/evidence/missions/p104_20261103_g01d_f1ce02281a29`。
- 回退 原始运行 `/home/robot/commercial_mobile_robot/evidence/missions/p104_20261103_g01d_e5a705a8845d`。

## 证据目录

Ubuntu 证据根为 `/home/robot/cmr-phase2-pipeline-kBHLBk`。历史三段冻结基线、既有 G01 和 G02 原证据及 P2-03 交付证据均保留在现有目录。

| 位置 | 内容 |
|---|---|
| `baseline/source-files.json`、`release2/source-files.json`、`live-audit-apply/source-files.json` | 原主工作区、构建快照和实际应用结果 |
| `complexity.json` | 按文件、类型、模板与消息的可复查统计 |
| `release2/core-release.log`、`release2/full-ros.log`、`release2/p1-takeover-affinity/result.json` | 数学、安装后 ROS、P1 资格 |
| `release/performance-retest` | 原扫码输入哈希、原始测时、跟踪压力 |
| `release2/replay-detector`、`release2/replay-crossing-retest`、`release2/replay-occlusion` | 原始录包、脚本输入、独立真值评分和逐帧结果 |
| `release2/gazebo-affinity` | 最新的 Shadow、Replacement、回退和独立 bag 审计 |
| `RESUME.md` | 源码、结果及恢复入口 |
