# Phase 2 运行绑定

当前实施与验收遵循 [Phase 2 数据合同](data_contract.md) 和 [状态估计合同](estimation_contract.md)。权威源码位于 `cmr-ubuntu:/home/robot/commercial_mobile_robot`。部署前在独立目录构建并测试，通过后再对比实际工作树。

| 职责 | 当前入口 |
|---|---|
| 仿真进程所有权 | `tools/run_trial.py`、Runner 的 ProjectLock 和 ProcessSupervisor |
| 运动授权和任务 | `tools/execution/profile.py`、`tools/delivery/profile.py`、P1 Mission 和 Gate |
| 适配、融合、有效输出 | `sensor_health_node.cpp`、`p2_estimation.launch.py`、`config/p2/ekf.yaml` |
| 感知与跟踪 | `perception:=true` 在同一运行内额外启动检测和跟踪。Runner 的可选 `perception` 配置同步记录同名空间话题。 |
| 传感器和 TF 路由 | `tools/p2/runner_profile.py`，具体见 [来源](sensor_sources.md) 和 [TF 权属](tf_ownership.md) |
| 验收入口 | `tools/p2/run_case.py --help`，其 `--check` 前置检查只读 |
| 停稳证据 | `docs/contracts/p1-stop-evidence-v1.md`，停车辅助真值沿用仿真原反馈路径 |

纯 C++ 库使用 Eigen3 和 GTest，可用 `-DCMR_TRACKING_WITH_ROS=OFF` 单独构建。ROS 隔离运行显式指定测试 Domain、LOCALHOST 发现模式和 `--manifest`。袋审计通过 `tools/p2/audit_bag.py` 读取归档，估计比较使用真实 Gazebo 模型轨迹作为独立真值。`tools/p2/audit_perception.py` 使用新接口读袋，检查扫描对齐、协方差和到期轨迹。旧版袋使用各自冻结的 ROS 接口。

运行哈希、传感器标定、P1 关键回归及受控接管资格的实测入口见 [重构报告](minimal_defensive_refactoring_report.md)。历史 G01 r0 绑定和原规划资料继续保存在其各自的证据目录。
