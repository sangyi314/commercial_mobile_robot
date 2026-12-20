# Phase 2 源码学习指南

从数据流开始阅读。先选一帧扫描，沿时间戳分别找到它使用的融合位姿、对应的检测批、参与更新的目标轨迹和预测原点。P1 的任务与速度权限在这条链之外，由 Runner 统一启动和留证。

```mermaid
flowchart LR
    Sensors[轮端和 IMU] --> Adapter[估计输入适配]
    Adapter --> EKF[robot_localization]
    EKF --> Detection[逐束投影和聚类]
    Scan[LaserScan] --> Detection
    Detection --> Track[CV 卡尔曼和关联]
    Track --> Forecast[同节点生成 7 点预测]
    Forecast --> Probe[只读探针和 RViz 标记]
    Truth[Gazebo 独立位姿] --> Audit[离线评价]
    Forecast --> Audit
```

| 阶段 | 从这些函数开始 | 顺着输入到输出阅读 |
|---|---|---|
| P2-01 | `src/cmr_tracking_ros/src/sensor_health_node.cpp` 的 `receive`、`release_waiting`、`send`、`publish_filtered`；`input_adapter.cpp` 的 `wheel_odom`、`angular_imu` | 轮端取车体系纵向速度，可选源合格的零侧向观测。IMU 先减 z 方向偏置并旋转至车体系。两路保留真实时戳和方差，由同一份 `ekf.yaml` 告诉 robot_localization 要融合的分量。滤波结果经发布边界检查后成为 `odometry/filtered`。Shadow 中 Nav2 继续用原公开 TF。 |
| P2-02 | `src/cmr_tracking_ros/src/detection_node.cpp` 的 `receive_pose`、`receive_scan`、`process_scan`、`publish_scan`；`src/cmr_tracking/src/{scan_geometry,clusterer,detection}.cpp` | 用首束时刻和递增间隔计算逐束时间，过滤不可用距离。由固定 URDF 和一条可信 odom 动态边构造 TF2 Buffer。每束用两端包围的实际位姿插值，转换成 odom。按邻束角距和点距划分簇，求质心/范围及量测、簇形状、外参和自车位姿传播的协方差。末束为检测批时戳。 |
| P2-03 | `src/cmr_tracking/src/track_manager.cpp` 的 `step`、`snapshot`；`association.cpp` 的 `associate`；`cv_kalman_filter.cpp` 的 `predict`、`correct` | 先把轨迹副本传播到检测时刻，再用马氏距离和物理速度门做全局一对一分配。只用真实匹配更新位置与速度，协方差用 Joseph 形式更新。漏检时保留短时滑行，超期后撤下。`snapshot` 单独传播副本，原滤波更新参考点不动。 |
| P2-04 | `src/cmr_tracking_ros/src/tracking_node.cpp` 的 `receive_detections`、`publish_tracks`；`src/cmr_tracking/src/prediction.cpp` 的 `predict_track` | 每个确认或短时滑行目标从同一状态参考时刻调用已有 `CvKalmanFilter::predict`。零时域是当前 XY，未来点用 F/P/Q 传播并取 XY 块。观测年龄始终来自真实匹配。检测提交后尝试发布，同一 ROS 时间水位的重试约 5 ms，空闲维持约 20 Hz 滑行快照。 |
| P2-05 | `src/cmr_tracking_ros/launch/p2_system.launch.py`；`scripts/prediction_probe.py` 的 `check`、`receive`、`tick` | System Launch 复用状态估计 Launch。探针订阅固定作用域内的预测，核查 odom、顺序、ID、有限数、协方差、7 个偏移和有效期。稳态超时和时钟回退清掉可用状态。标记和实验记录可选。 |

### 在 Ubuntu 启动已具备证据的集成用例

以下命令使用当前源码构建的 overlay、配套的 manifest 和新命名空间下录制的 MCAP。[P2-05 开发与验证](p2-05_development_and_validation.md) 中的历史快照与录包仍使用原始话题名。Runner 负责 Gazebo、原 P1 授权和仿真退出。`--check` 可先验证参数和输入绑定。

```bash
root=/home/robot/commercial_mobile_robot
cd "$root"
source /opt/ros/jazzy/setup.bash
source "$CMR_P2_SNAPSHOT/repo/install/local_setup.bash"
ros2 pkg prefix cmr_tracking_ros
python3 -B tools/p2/run_case.py --stage P2-05 --case P205.PipelineSmoke \
  --manifest "$CMR_P2_MANIFEST" --output "$CMR_P2_NEW_EVIDENCE"
```

从 `repetition-001/check.log` 的 `run_id` 取 `$CMR_P2_RUN`。在另一个终端加载同一 ROS overlay，以及运行 `artifacts/profile.json` 记录的域和 DDS 配置。只看这一轮的话题与 TF。

```bash
ns=/cmr_perception/$CMR_P2_RUN
ros2 topic list
ros2 topic echo "$ns/odometry/filtered" --once
ros2 topic echo "$ns/detections" --once
ros2 topic echo "$ns/tracks" --once
ros2 topic echo "$ns/predictions" --once
ros2 run tf2_ros tf2_echo odom base_footprint
```

### 用 RViz 看已封盘的感知结果

使用保存的 MCAP。三条 MarkerArray 都在 odom 平面。打开 RViz2，将 Fixed Frame 设为 `odom`，添加三个 MarkerArray 显示，指定 `detections_markers`、`tracks_markers`、`predictions_markers` 对应的全名。橙点是质心，蓝线是速度方向，绿线是预测序列。

两个终端使用同样的隔离域设置。`CMR_P2_RUN_DIR` 为原始录包所在试验根目录。

```bash
export ROS_DOMAIN_ID=95 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ns=/cmr_perception/$CMR_P2_RUN
ros2 run cmr_tracking_ros prediction_probe.py --ros-args \
  -r __ns:="$ns" -r /clock:="$ns/filter_clock" -p use_sim_time:=true -p markers:=true
```

```bash
export ROS_DOMAIN_ID=95 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ns=/cmr_perception/$CMR_P2_RUN
ros2 bag play "$CMR_P2_RUN_DIR/bag" --topics "$ns/filter_clock" \
  "$ns/detections" "$ns/tracks" "$ns/predictions"
```

单独开 RViz2 终端运行 `rviz2`，沿用相同 ROS 域和 overlay。暂停回放超过消费时限，预测标记会清除。重新播放需要重新启动探针。

### 单项测试与评价

```bash
ctest --test-dir "$CMR_P2_SNAPSHOT/core" -R '^P201\.' --output-on-failure
ctest --test-dir "$CMR_P2_SNAPSHOT/core" -R '^P202\.' --output-on-failure
ctest --test-dir "$CMR_P2_SNAPSHOT/core" -R '^P203\.' --output-on-failure
ctest --test-dir "$CMR_P2_SNAPSHOT/core" -R '^P204\.' --output-on-failure
python3 -B -m pytest -q -o addopts= tests/p2/test_prediction_evaluation.py
python3 -B -m tools.p2.audit_perception --bag "$CMR_P2_RUN_DIR/bag" \
  --run "$CMR_P2_RUN" --predictions --output "$CMR_P2_AUDIT_JSON"
```

`evaluate_prediction.py` 使用固定真值身份评分。先读输入来源和 split，再看报告中的完整 ADE/FDE、逐时域覆盖和可用率。每点原始结果在 `points.jsonl`，完整/部分统计在 `anchors.jsonl`，同图对照两种覆盖率。接收链用同进程的 steady 时间差，物理观测年龄从 ROS 时钟减最后一次实际观测。两种时间都应能追到各自原始记录。

P3 若消费此接口，使用同一运行作用域的预测快照。点 (h) 的目标时间等于 Header 加偏移。单条有效截止为 `min(reference + 0.2 s, last_observation + 1 s)`，消费者另设 0.30 s steady 断流检查。ID 只在当前作用域可比较。空批、乱序、过期、断流以及重定位后重新起跑，都要更新可用性并丢弃旧缓存。CV 椭圆是模型不确定性，P3 使用域需单独验证。
