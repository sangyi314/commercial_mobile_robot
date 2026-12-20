# P2-01 传感器来源

| 话题 | 仿真数据来源 | 状态估计中的用途 |
|---|---|---|
| `/odom` | Gazebo DiffDrive 根据左右轮 JointPosition 积分，经当前运行的 bridge 发布。原配置 30 Hz，P2 默认标定配置请求 100 Hz，已单独验证的侧滑模型对应 334 Hz。派生模型及实测频率分别取证。 | `vx` 和其有效方差。侧滑模式的零侧向观测须有与轮端模型匹配的独立标定。 |
| `/imu` | TB3 的 `tb3_imu`，随派生 SDF 挂在 `base_link`，仍使用 ROS 帧 `imu_link`。 | 旋转到 `base_footprint` 后的 `wz`、噪声和零偏。 |
| `/clock` | 当前仿真 bridge 或显式指定的离线播发者。 | 统一传感器时序和 EKF 私有 clock。 |
| `/scan` | Gazebo GPU LiDAR，`base_scan`。 | P2-02 的感知数据，与 P2-01 估计独立。 |
| `body_odom` 与 Gazebo 独立轨迹 | 原 P1 停车辅助、离线评估。 | 停车证据和真值比较。 |

Runner 通过相同的 TB3 URDF 获取 IMU 安装位姿和车体固定旋转，另存本轮模型字节。输入转换验证坐标系、数值、协方差和时间。缺失有效方差时仅使用模型实际标定的轴。动态 TF 和激光的采样时间资格由感知阶段处理。验收阈值列于 [估计合同](estimation_contract.md)。

P2-02 以原始扫描、同轮 EKF 和固定雷达外参做运动补偿。逐束时序与静态地图对齐见[共享合同](data_contract.md)。
