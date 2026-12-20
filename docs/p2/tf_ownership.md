# Phase 2 TF 权属

| 边 | Shadow | Replacement |
|---|---|---|
| `map → odom` | AMCL | AMCL |
| `odom → base_footprint` | Gazebo DiffDrive 经 `execution_bridge` 转发 | `sensor_health` 对有效的 EKF 估计调用官方 TransformBroadcaster |
| 固定车体及传感器外参 | robot_state_publisher 根据同款 URDF 发布 | 同左 |

估计数学只使用冻结 URDF 内的固定外参。滤波器的官方 TF 监听 remap 到私有话题。Replacement 中，公开的 odom 消息和 TF 由同一已校验估计生成。TF 监测只观察竞争写者，观察值不参与估计。

Runner 先在新派生配置中删除旧 DiffDrive 的 ROS TF 路由并保留 raw `/odom`。Launch 只在具有当轮资格文件的 Runner 下启用 replacement。正式启动前观察五秒动态及静态 TF 并检查来源。运行期间，监测到另一写者发布以 `base_footprint` 为子帧的变换会使估计进程组退出，由原 Runner 和 Gate 接手故障处置。

回退关闭当前会话并确认进程清理完成后，使用原 P1 profile 和新 run_id 启动。派生运行文件、录包和角色日志保留在各自的运行目录。具体资格范围及区分历史 G01 的规则见 [估计合同](estimation_contract.md)。

P2-02 的 TF2 Buffer 由同一运行的有效融合里程计和冻结雷达外参填充。它按每束采样时间查询本地 odom，公共 TF 不进入该 Buffer。静态地图参与分类时，使用独立核验的固定 map 对齐，资格与误差预算按试验记录。P2-03 只使用检测的 Header 和本轮时钟。
