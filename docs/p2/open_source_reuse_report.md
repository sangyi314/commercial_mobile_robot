# P2-04 与 P2-05 开源复用记录

审查日期为 2026-12-12。实际平台为 Ubuntu 24.04 ARM64、GCC 13.3、C++17、ROS 2 Jazzy 和 Gazebo Harmonic。预测及集成使用现有工作区和系统已安装的库。冻结代码与系统包版本分别绑定到源码清单和构建证据。

| 方案与固定版本 | 许可证 | 决策和复用位置 |
|---|---|---|
| CMR P2-03 `CvKalmanFilter::predict`，本轮基础 HEAD `a4adc0e7c679b26d7977cb65d586333a049f7ab8` | MIT | 复用 `[x,y,vx,vy]`、连续白加速度 Q、`TrackManager::snapshot` 和局部 odom。P2-04 只从只读副本逐个计算 7 个时域，保留已有 q 和数值策略。 |
| Eigen 3.4.0-4build0.1 | MPL-2.0 为主，逐文件许可证随发行包 | 已在 CMR C++17/ARM64 构建中验证，继续用于矩阵及分解。 [Eigen 许可证](https://eigen.tuxfamily.org/index.php?title=Licensing_FAQ) |
| NumPy 1.26.4、SciPy 1.11.4 | BSD-3-Clause 为主，随发行包保留许可 | 离线使用分位数、线性代数、`linear_sum_assignment` 和二项区间。匹配有 0.30 m 门和虚项，独立于生产关联。 [SciPy 固定版 API](https://docs.scipy.org/doc/scipy-1.11.4/reference/generated/scipy.optimize.linear_sum_assignment.html) · [NumPy 许可](https://numpy.org/doc/stable/license.html) |
| FilterPy 1.4.5、Stone Soup `5dcfe81936c2f047db0732a11315ee663ecec9a8` | MIT、MIT | 调查了 Kalman 预测和连续白噪声模型。已有 C++ 内核具备所需能力，引入 Python 状态模型会增加语言桥接和两套调参。 [FilterPy 1.4.5](https://github.com/rlabbe/filterpy/tree/1.4.5) · [Stone Soup 固定版本](https://github.com/dstl/Stone-Soup/tree/5dcfe81936c2f047db0732a11315ee663ecec9a8) |
| TrajNet++ 工具 `39d56e0ee64ad85b71584e48819042aecd3ca434`、TrackEval `12c8791b303e0a0b50f753af204249e622d0281a` | MIT、MIT | 参考 ADE/FDE 和 MOT 评价边界。CMR 需要 odom 真值插值、锚点一次匹配、TTL、协方差椭圆及缺测分母。现有工具不能直接接收该数据和计数规则。 [TrajNet++ 固定版本](https://github.com/vita-epfl/trajnetplusplustools/tree/39d56e0ee64ad85b71584e48819042aecd3ca434) · [TrackEval 固定版本](https://github.com/JonathonLuiten/TrackEval/tree/12c8791b303e0a0b50f753af204249e622d0281a) |
| rosbag2/MCAP Jazzy 0.26.11、TF2 Jazzy 0.36.23 | rosbag2 与 MCAP 存储插件为 Apache-2.0，tf2_ros 为 BSD | Runner 继续写 MCAP，离线用 `SequentialReader` 做按话题、按原字节重放。继续使用 TF2 Buffer 的样本时变换和明确外参。 [rosbag2 Jazzy](https://github.com/ros2/rosbag2/tree/jazzy) · [TF2 Jazzy](https://github.com/ros2/geometry2/tree/jazzy/tf2_ros) |
| ROS 2 Launch 3.4.12、rclpy 7.1.12、robot_localization 3.8.3 | Apache-2.0，按 Ubuntu 所装包的 package.xml 核对 | 系统 Launch 复用原估计启动。`rclpy` 的时间跳变与 steady timer 用于只读消费。现有 `pytest` 夹具与 Runner 已控制进程退出，未增加并行的 `launch_testing` 流程。 [Launch Jazzy](https://github.com/ros2/launch/tree/jazzy) · [robot_localization](https://github.com/cra-ros-pkg/robot_localization) |
| ROS `message_filters` Jazzy | BSD（安装包声明） | 评估了同步器和 TF 消息过滤器。P2-02 的要求是按束采样时间并受首末位姿包围，通用 approximate-time 配对不能直接表达。P2-04 已消费同一份估计副本。 [官方代码](https://github.com/ros2/message_filters/tree/jazzy) |
| RViz2 14.1.24、Matplotlib 3.6.3。PlotJuggler `6a66d7db40c3d17c69dfd1b814d10cfb33540466` | RViz 各包许可随发行包，Matplotlib 为 PSF 派生许可，PlotJuggler 为 MPL-2.0 | RViz 使用标准 `MarkerArray`，Matplotlib 从评价原始数据直接绘图。现有功能够用，未加入 PlotJuggler 或专有插件。 [RViz Jazzy](https://github.com/ros2/rviz/tree/jazzy) · [Matplotlib 固定版许可](https://matplotlib.org/3.6.3/users/project/license.html) · [PlotJuggler 固定版本](https://github.com/PlotJuggler/PlotJuggler/tree/6a66d7db40c3d17c69dfd1b814d10cfb33540466) |
| ros2_tracing Jazzy `e19e186c3768bf8f8c86c752d4d57182dc4e68ea` | Apache-2.0 | Runner 的进程采样、`steady_clock` 基准和同探针时钟已足以定位当前瓶颈。未增加 LTTng 部署或依赖。 [固定版本](https://github.com/ros2/ros2_tracing/tree/e19e186c3768bf8f8c86c752d4d57182dc4e68ea) |
| DROW v2 官方资产 `DROWv2-data.zip`，SHA-256 `1537422ab02e14de0cbd60dfde60ca9efb354e9d48e4d7bcca5ecfcdbe0df227` | 测试子集 MIT。`reha` 子集 CC BY-NC-SA 3.0 | 仅处理五个 MIT 测试序列，归档留在证据盘。重用 CMR 极坐标投影与聚类。缺逐束时间、持续轨迹 ID 和本站独立运动证据。 [官方发布](https://github.com/RWTHVision/DROW/releases/tag/v2) · [来源许可](https://github.com/RWTHVision/DROW#license) |
| JRDB 2019 原始数据集 | CC BY-NC-SA 3.0 | 调查了多模态和 3D 标注。官方数据与 CMR 单层扫描的原始计时与外参条件不同，需要单独转换和对齐报告。未拉取或再分发。 [JRDB 数据页](https://jrdb.erc.monash.edu/dataset/) |
| ros2_control Jazzy `03f113af244be9309a93919b215494cf50947bfb` 与 ros2_controllers `bf44820dcca609507a1e29c1af02b31e03f8c39a` | Apache-2.0 | `diff_drive_controller` 可用真实轮端反馈生成里程计，支持输入超时。未来在设备驱动、独立急停和 watchdog 具备时评审。当前没有部署硬件控制组件。 [Jazzy 官方文档](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html) |

DROW 署名采用 Lucas Beyer、Alexander Hermans、Bastian Leibe 的《DROW: Real-Time Deep Learning based Wheelchair Detection in 2D Range Data》，以及 Lucas Beyer、Alexander Hermans、Timm Linder、Kai O. Arras、Bastian Leibe 的《Deep Person Detection in 2D Range Data》。本周实测只使用其数据，源码和证据包不带第三方模型权重或受限子集。 [两篇论文与数据说明](https://github.com/RWTHVision/DROW#citations-and-thanks)

本轮新增 ROS 执行依赖为已安装的 `rclpy`、`geometry_msgs` 与 `visualization_msgs` 声明。前两阶段原有依赖保持。单独的预测状态节点、GID/UUID 框架或第三方算法代码均未进入生产包。
