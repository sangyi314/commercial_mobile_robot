# P2-01 状态估计合同

本文件修订 Master Plan 第 12 节 P2 的估计交付，以及 P2-PLAN-2.0 的 P2-01 任务书、共享合同和验收项。同仓库的 P2-01 实现、配置、测试以这份合同为准。已有 `cmr.p2/1.1` 快照和原始验收继续按自己的版本解释。

## 状态估计和感知的边界

P2-01 将仿真的轮关节反馈里程计 `vx` 和 IMU `wz` 送入 `robot_localization`，输出局部 `odom → base_footprint` 估计。原始消息和经校验的融合结果使用 ROS 标准消息。轮端与 IMU 的模型、已绑定的 URDF、包版本和运行方式记录在试验档案。

P2-02 负责读取 scan、验证采样时间、查询采样时刻的坐标变换，以及判断感知输入和地图背景能否使用。扫描缺失会使相应感知结果不可用，EKF 根据自己的传感器继续估计。P2-03 负责目标身份和算法状态连续性。P1 继续独占 Mission、Gate、停车和任务恢复的职责。

## 数据和时间

| 路径 | 输入或输出 |
|---|---|
| `/odom` | `nav_msgs/Odometry`，`odom`、`base_footprint`。轮速协方差读回有效值，未知值使用同传感器模型的标定。 |
| `/imu` | `sensor_msgs/Imu`，`imu_link`。使用 Runner 的固定 URDF 外参，去除已标定零偏，旋转角速度和协方差。 |
| `/clock` | 单一已选的当前仿真或离线来源。适配器将可信的前进时钟送往 EKF 的私有 `filter_clock`。 |
| `/cmr_perception/<run_id>/odometry/filtered` | 单一估计发布者。ROS 原时戳严格递增，位姿和 twist 的帧分别是 `odom`、`base_footprint`。 |

运行环境负责将预期的轮速和 IMU 数据送到 `/odom`、`/imu`。SensorHealth 按话题校验样本，不检查这两路的发布者 GID。发布者更换不会清空等待队列或重置时间水位。多源同时发布时，节点无法按身份区分，运行环境应隔离其他来源。`source_node` 和 `source_namespace` 只指定时钟来源，内部滤波输出须来自同一命名空间的 `ekf_filter_node`。

轮速和 IMU 的最大消息年龄分别为 200 ms、100 ms。20 ms 以内的轻微未来帧只等待 clock，steady 期限为 20 ms，每路最多五帧。时钟前进或新测量到达时处理队列，先按接收时的 steady 时间淘汰过期样本，再释放时钟已追上的样本。无事件时延后清理，等待期限不延长。超过限制、重复或乱序的单帧直接丢弃。可信 clock 超过 300 ms steady 时间未前进时，或任一传感器持续陈旧时，有效输出暂缓。两路恢复新鲜、时间顺序和融合输出均合格后恢复发布。

同一运行中，一旦发生时钟回退、时钟或 EKF 写者更换，整个估计与感知组退出。重新启动、局部原点重建或 bag seek 使用新 `run_id` 和新命名空间。下游按共享合同检查时戳和持续缺测，缺少更新的上次样本不能作为当前有效性的证据。

## 坐标变换及其所有权

- 估计使用 URDF 的 `base_joint` 和 `imu_joint` 固定旋转。候选数学链与机器人模型使用同一份已冻结的 URDF。轮速和经适配的 IMU 都以 EKF 的车体帧提供。滤波器自己的官方 TF 监听入口 remap 到私有话题。
- Shadow 由原 DiffDrive bridge 发布 `odom → base_footprint`。Replacement 由适配器通过 `tf2_ros::TransformBroadcaster` 发布与有效估计同帧、同时间、同位姿的边。Runner 先移除旧 bridge 的动态路由，保留 raw `/odom`、原速度出口及停稳反馈。启动时验证旧边缺席，接管后监测到其他写者发布 `base_footprint` 子边会终止估计。故障停流和任务处置使用原进程监督与 Gate。
- 下游需要时变变换时优先使用 `tf2_ros::Buffer` 和 `TransformListener`，在本次采样时间查询，允许缓存在样本间插值。使用前须由受控图和入口路由确定关键边所有权。若来源确认需要在入缓存前逐帧执行，先隔离来源或采用已验证的数据入口，再供缓存消费。公共话题旁路监听只适合监测，不能为已经入缓存的未知变换补发有效资格。

## 接口迁移

运行数据使用[全阶段共享合同](data_contract.md)的 `cmr.p2/2.1` 接口。历史快照的 `P2Context`、`P2Meta` 和健康广播继续按存档版本解释。P2-02 将同一次运行的已验证融合里程计送入 TF2 Buffer，使用相同 URDF 提供静态外参。

已标定侧滑的差速仿真源可选 `wheel_lateral_constraint`，向 EKF 提供零侧向速度及实际侧滑残差方差。校验 DiffDrive 内容与留出报告、已绑定的轮端频率和原 IMU 模型。未选择该模型时维持 `vx/wz`。在新模型上以同样的 Shadow 与接管子门验证。设备/地面变化须重新确定适用性。

## 输入时间记录

常规运行不写逐帧 CSV。直接启动时，只有显式传入未占用的绝对路径 `trace_path` 才记录。Runner 的 P2 配置可设 `trace_inputs: true`，输出为 `runtime/p2-input-time.csv`。`P201.Resource` 和 `P205.Stability` 使用同一份资源评价，自动启用该项。隔离的 `P201.FaultTime` 测试使用自己的临时路径。

## 验收与运行入口

| 项目 | 判定 |
|---|---|
| 纯数学和边界 | CTest 验证坐标数学、协方差、时间界限和随机乱序。 |
| ROS 隔离 | 安装后的适配器与 EKF 验证 clock 异步、时钟回退、轮或 IMU 超时与恢复。注入公共 TF 冲突时，shadow 的估计仍由可信输入计算。验证接管监测退出及下游官方 TF 异步查询。 |
| Shadow | `P201.ShadowSmoke` 运行一轮 60 s 静止，独立 Gazebo 真值与原位置、角度阈值对照，有效估计间隔不超过 300 ms。 |
| 受控接管前置 | 同源码指纹、HEAD、模型的实测 shadow，通过 `P201.TakeoverP1` 的 P1 注册 CTest 和 E01/E02/E03/E06/E07、D01/D03/D04/D09/D10，生成带实际报告哈希的 `GAZEBO_TAKEOVER_SMOKE` 资格。 |
| Replacement | `P201.TakeoverSmoke` 使用新运行，在 Runner/Gate 下走直行 Mission，验证原独立末端误差和任务终态，检查旧路由退出与有效估计的 TF 对应。 |
| P1 完整与 G01 | `P201.P1Regression` 和静止、直行、双向旋转、资源的完整矩阵各自保留独立声明。受控接管试验资格只覆盖当轮 Gazebo，G01 放行仍需要完整的实际证据。 |

将代理注入的 Gazebo 重复故障矩阵替换为受控的 ROS 隔离用例，保留真实 Gazebo shadow、replacement、独立真值、TF 路由和 P1 任务证据。删除 10 次 scan 加 2 秒估计恢复条件、TF 全图边数限额和上下文 UUID 测试，它们在新数据路径上无对应的数学或安全作用。完整资源测试保留两路最低频率、时间年龄、CPU、RSS 和实时因子，恢复与超时由实际消息间隔核验。

通过 `tools/p2/run_case.py --help` 查看入口。Runner 配置继续兼容 `cmr.p2/2.0` 清单，可选 `perception` 启动检测与跟踪。标定文件沿用独立的 `cmr.p2/1.1` 格式，Runner 核对传感器哈希与标定资格。
