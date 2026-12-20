# Phase 2 数据合同 `cmr.p2/2.1`

## 数据流与职责

| 阶段 | 输入 | 输出 |
|---|---|---|
| P2-01 | 轮式里程计、IMU、仿真时钟、固定外参 | 经校验的标准 `nav_msgs/Odometry` |
| P2-02 | `LaserScan`、融合里程计、固定雷达外参及可选的已对齐静态地图 | `DetectionArray` |
| P2-03 | `DetectionArray`、同一路时钟 | `TrackArray` |
| P2-04 | `TrackArray` | `PredictionArray`，见 P2-04 任务书 |
| P2-05 | 原始输入、各阶段输出、独立参考、P1 任务证据 | 可复验的集成与验收记录 |

P1 保持对任务、速度授权、取消、停稳和交接的独占控制。P2 输出是估计和感知数据。检测、跟踪与预测不提供速度指令或自由空间结论。

## 一个运行作用域

Runner 为一轮试验绑定模型、启动配置、ROS 域和 `/cmr_perception/<run_id>`。离线回放使用独立 ROS 域和新命名空间。启动估计与感知后，所有进程一起退出。时钟回退、局部坐标原点重建或重启时结束本轮。重新启动或 bag seek 以新作用域开始。作用域内估计、检测和跟踪各有一个由 launch 创建的写者。只有这一组节点使用内部输入话题，外部 ROS 图通过仿真域和 Runner 管理。

批次使用 `std_msgs/Header`。时间为同一 ROS 时钟中严格递增的纳秒，帧为局部 `odom`。检测时戳是最后一束光的采样时刻。空的完整检测批仍是实际观测。丢失、无有效变换、超时或时序不合格的扫描不生成批次。跟踪时戳为所发布状态的预测时刻。它可晚于最近一次检测，观测年龄从最后一次与该轨迹关联的检测计算。输出停止、空数组和轨迹从快照中消失都不表示空间已清空。

### 估计与坐标变换

[状态估计合同](estimation_contract.md)定义轮、IMU、时钟有效性和接管边界。P2-02 直接用本轮合格估计填充 TF2 Buffer 的动态边，并将同份 URDF 的固定 `base_footprint → base_scan` 边写入一次。公共 `/tf`、`/tf_static` 不进入这份 Buffer。TF2 在有界、首尾受实测包围的范围内计算每束光的变换，点云输出始终在这条局部坐标链中。双端之间相邻里程计最大间隔为 200 ms。未来时间容差为 20 ms。为等待 30 Hz 估计的后一个插值样本，扫描最多等待 75 ms steady 时间。检测输入的有效年龄上限为 300 ms，接收乱序和重复不刷新水位。

静态地图仅用于观测分类。配置提供本轮已核验的固定 `map ← odom` 平面变换时才启用。地图、起始对齐、误差界和对齐持续区间由试验清单证明。使用场景必须满足原地图定位误差预算。在 Shadow 中也不把 P1 DiffDrive 坐标与 EKF 坐标混合。地图或对齐条件缺失时使用 UNKNOWN。需要在线地图重定位的应用必须另行确认参考系和分类误差，先关闭本功能。

### 检测

`detections` 是最多 128 个位置观测的、有序单次扫描快照。每个位置为 `[x,y]`，单位米。协方差为行优先 `2×2`，单位 m²。质心表示可见激光点的均值。矩阵包含量测、簇形状、遮挡、自车位姿及噪声下限。同一扫描共享的自车误差没有表达跨目标相关项。每条记录有分类（STATIC_SUPPORTED、POTENTIAL_DYNAMIC、UNKNOWN）和 `extent_xyxy=[xmin,ymin,xmax,ymax]`。跟踪以范围检查合并、遮挡及重捕获的几何支撑。批次 `complete` 为 false 表示本次有可用观测，但未观测的区域不足以计一次确认窗口内的漏检。

逐束定时使用首束 stamp 和 `time_increment`。只对具有独立来源证明的瞬时扫描接受零增量和零扫描时间。缺少时间或变换不使用最新 TF 代替。

### 跟踪

`tracks` 是最多 64 条轨迹的完整快照，标识为本轮单调分配的正整数 `track_id`，不会在一轮内重复使用。状态为 `[x,y,vx,vy]`，协方差行优先排列，使用对应的 SI 单位。生命周期为 TENTATIVE、CONFIRMED、COASTING。下游只使用确认或短时滑行且观测年龄严格小于 1 s 的轨迹，必须校验状态数值、消息年龄和协方差。已确认轨迹超过 2 s 无观测从快照中移除。未确认目标超过 1 s 移除。没有检测时只生成预测副本，不前推最近一次有测量更新的滤波状态。旧数据不作为新观测使用。

### 预测

跟踪节点发出同 Header 的 `TrackArray` 和 `PredictionArray`。后者最多 64 条，字段为 `track_id`、`observation_age_s`、`valid_until` 与 7 个时间点。每点给出时域偏移、XY 米坐标和行优先 2×2 协方差（m²）。时域固定为 0、0.5、1、1.5、2、2.5、3 s。零时域是状态的 XY 位置和该协方差块。

仅确认和短时滑行、观测年龄小于 1 s 的轨迹可生成预测。有效期为参考时间加 0.20 s 与最近实际观测加 1 s 中较早者。消费者独立使用 0.30 s steady 断流超时，时间回退或运行作用域更新清掉缓存。观测不能用重复发布续期。目标时域不可作为有效期。

完整批次共同使用 odom 和单调 Header。预测协方差来自未校准的 CV 传播，跨目标共同误差没有联合表示。对于空批、缺测、过期、消费者启动和上游退出，应单独识别可用性。权威运动出口与 P1 任务机制维持原合同。

## 逐字段迁移

| 旧字段 | 旧生产者、消费者和用途 | 归属 |
|---|---|---|
| Context 的 `schema_version, mode, run_id, config_hash` | 估计适配器生产，检测和跟踪核对部署 | 启动配置、命名空间、清单 |
| Context 的 `context_id, authority_session, clock_epoch, odom_epoch` | 估计适配器生产，感知切分时间和坐标段 | 同一运行作用域。回退或重建结束作用域 |
| Context 的 `gate_epoch` | P1 Gate 生产，估计复制，跟踪用于复合身份 | P1 自身授权合同 |
| Context 的 `map_version, localization_version` | 估计复制地图和定位段，检测与跟踪筛选 | 地图审计。地图只参与 P2-02 分类 |
| Context 的 `sequence, health, reason` | 估计广播，检测、跟踪、评估器筛选 | 可用输入与时间水位，诊断日志 |
| Meta 的 `schema_version, frame_id, context_id, clock_epoch, odom_epoch` | 检测/跟踪复制与校验 | 消息帧、原时戳、运行作用域 |
| Meta 的 `source_level, execution_mode, source_id, config_hash, model_version` | 算法节点填写，试验评估核对来源或选择模型 | 启动验证、试验清单 |
| Meta 的 `map_version, localization_version, producer_session, sequence` | 检测/跟踪生产并做顺序和一致性检查 | 地图清单、同轮写者、时间水位 |
| DetectionArray 的 `sensor_stamp_ns, scan_end_stamp_ns, reference_time_ns` | 检测从原 LaserScan 计算，过滤器使用末束时间 | 原扫描、批次 Header |
| DetectionArray 的 `scan_id, receive_ros_ns, timing_mode, health, reason` | 检测诊断、跟踪筛批、离线评估 | Header 与原输入、配置、日志。用 complete 表达有效的部分观测 |
| Detection 的 `detection_id, point_count, first_beam_index, last_beam_index, covariance_model, quality_flags` | 检测平行输出，跟踪标识和诊断 | 数组下标为本批编号。簇统计与标志在算法内部和原始记录。固定 R 模型在配置 |
| Detection 的 `extent_min, extent_max, centroid, covariance, classification` | 检测生产，跟踪关联与遮挡恢复 | 范围、位置、R、分类 |
| TrackArray 的 `state_version, reference_time_ns, health, reason, deleted` | 跟踪生产，诊断及拟议消费者对照版本与删除 | Header 与完整快照。断流以消息年龄判断 |
| Track 的 `tracking_instance, track_id, state_version` | 跟踪分配与复制，原评估器组合关联 | 运行作用域内的 track_id |
| Track 的 `state, covariance, reference_time_ns, last_observed_time_ns, lifecycle` | 跟踪滤波器生产，预测使用 | 状态、协方差、批次时间、观测年龄、生命周期 |
| Track 的 `hits, misses, classification, extent_min, extent_max, covariance_model, association_ambiguous, last_detection_key` | 跟踪生产，既有回放和诊断 | 窗口、分类、歧义保留在有实际算法用途的位置。统计由日志或评估器重建 |
| TrackTombstone 的 `tracking_instance, track_id, deleted_at_ns, reason` | 跟踪生产，评估器读入 | 当前快照缺席或整轮停流。旧 bag 保留原解释方式 |

旧 `cmr.p2/1.1` 录包由与其匹配的冻结消息包解析。更新消息定义后对旧数据采用显式离线转换或对应版本的工具。存档格式、历史结果和原始消息字节继续保留。试验清单记录来源等级、模型、配置、源码和依赖哈希及原始数据位置。机器人运行消息仅传递算法数据。
