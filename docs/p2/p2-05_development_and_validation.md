# P2-05 开发与验证

`p2_system.launch.py` 启动或接入同一套估计、检测、跟踪与预测。P2 用现有 Runner 录 MCAP，并用只读探针区分预测有效、失效、空快照和重置。增加了静止障碍物、横穿、遮挡的 Runner 场景，以及独立 Gazebo 目标位姿记录。P1 运动权限、停止观察和交接由原链路处理。

## 现阶段可核验的结果

- 安装态 P2 35 个 CTest、19 个隔离 ROS 用例通过。定点重复原 bag 审计时，因 TF 消息早于 `/clock` 的样本继续在同一原始袋上验证，外出窗口为 84.336–85.344 s，共 85 个审计样本。
- 100 Hz 原基线模型的 Shadow 过完整 Runner/录包契约。捕获 1,983 组同一时刻的跟踪和预测。当前 100 Hz 源的接管资格以最新记录为准。
- 优化后 334 Hz 横穿的有效观测窗口为 60.066 s。300/300 扫描对应检测，4,031 个观察匹配的扫描到首预测 p99 为 10.12 ms，最大 115.67 ms。上一部分试验的 p99 为 56.29 ms，其中检测到首次预测的 p99 为 49.82 ms。发布由等待 50 ms 定时器改为检测提交后立即尝试，保留严格单调时戳和滑行快照输出。
- 334 Hz 的感知袋审计通过，整轮 Runner 为 FAIL。真实 `WAIT_HANDOVER` 中到达证明已过期至少 3.108 s，停稳证明至最后一个任务 tick 仍余约 194 ms。原始 MCAP、Gate 独立停稳报告、原任务数据库和首败分别归档。DROW 五个真实扫描序列通过空间处理，每个原文件及输出都保留散列。

## 334 Hz 到达续证

在最近的失败中，`BODY_WINDOW_MISSING` 在交接前约 3.5 s 内为 149 次，`WINDOW_PROVEN_BODY_POSE` 为 26 次。独立 Worker 当时能对应到 136/149 次缺少处于轮窗口右端或更晚的 body 样本。两个 334 Hz 失败的实际 Stop 更新间隔多次达 320–445 ms，超过现有 200 ms 有效期。到达窗口只在 Stop 尚有效时积累，更新相隔超过允许间隔会重新起算。100 Hz 对照在同一类交接等待取得 63 次到达续证，任务按原条件完成。Worker 接收顺序用于定位异步窗右端，等同于订阅方内部时序仍需逐进程探针。

续证对照证据为 `resume-20261212/g01-334-handover-timeline.jsonl`。运行中拒绝和离线 bag 审计的早到 TF 缺样是两类现象。P1 停稳样本数、时限、授权和到达数值判据保留。100 Hz 的零侧向观测只有在独立标定及同源回放通过后才使用。

## 入口与门

用本轮构建目录的 `install/local_setup.bash`。`tools/p2/run_case.py --stage P2-05` 提供 `P205.PipelineSmoke`、`P205.Pipeline`、`P205.Stability`。正式报告将 Runner 退出、袋与数值、性能目标及软件门的其他先决条件分别记录。真实 LiDAR 空间回放使用 `tools/p2/audit_drow.py`。H0 设备和 H1–H7 的实际授权条件见[硬件盘点](hardware_inventory.md)及[硬件合同](hardware_contract.md)。

每项正式状态见 [G05 记录](G05-status.json)。仿真结果不覆盖实体硬件接口和停止反馈。


## r3 定点复验

r2 的三场景九轮有七轮通过。第 5 轮在 `NAV_READY` 环节无法按时发现 `list_parameters`，原始日志在 `p104_20261103_g01d_4b8b179b2b36/logs/p2-ekf-parameters.log`。实际 EKF 进程和感知输出已经启动。当时工具只使用 3 s 等待第一个服务。现在两个只读客户端同时创建，共用原 8 s 总预算。对延迟 4 s 出现的私有 ROS 服务，旧工具退出 1，新工具退出 0，实测在 `/home/robot/cmr-p2-validation-KnOMn2/resume-20261212/parameter-discovery-ros-private-ab`。公共时钟错误的负例也保留。

第 9 轮在 `p104_20261103_g01d_7d34f8275724/runtime/failures.json` 记录交接失效和独立停稳审计失败。相同的 Shadow 首败出现在 `p104_20261103_g01d_e40a9e87683a`。请求前查询时刻为 71,108 ms，两个证据截止为 71,099 ms。P2 仿真仍使用同一个任务、交接入口、独立停稳证明和 P1 服务，只在原预算内等待查询里的到达和停稳同时有效后发送。服务端继续判定实时授权和证据资格。对应记录为 `/home/robot/cmr-p2-validation-KnOMn2/resume-20261212/r2-shadow-handover-root-cause.json`。缺正式观测窗口时不计算该轮的达标值。

固定候选 `8e2ed2364b6a7e9b9644f314b77e6a8fb593580e59058c8b1d830989a6cf56f4` 的 100 Hz 横穿在 `60.078` s 有效窗口中，探针观察到 301 帧扫描及 301 个检测批，扫描接收到首个预测接收的 p99 为 6.929 ms。Runner、估计和预测袋审计均退出 0。运行 ID 为 `p104_20261103_g01d_6d81bc1d1e52`。同快照两个 P2 包的 35 项 CTest 和 19 项隔离 ROS 试验通过。规范 Python 结果为 521 通过、4 项已知旧失败、7 跳过。未封盘的试验看其原日志和队列状态。

在 Ubuntu 上用 `CMR_P2_SNAPSHOT=/home/robot/cmr-p2-validation-KnOMn2/release-20261212-r3`，`CMR_P2_MANIFEST=/home/robot/cmr-p2-validation-KnOMn2/resume-20261212/release-native-r3/qualified-05.json`。原包读取和源码学习命令见 [学习指南](phase2_source_code_learning_guide.md)。


### 2026-12-12 暂停时的实测结论

同一 R3、100 Hz 模型下，Shadow、替换直行、回退均退出 0。独立探针确认桥接、估计、桥接三个阶段各一个 `odom → base_footprint` 发布者。替换包内 1,885 对同时间戳姿态全部相同，重复时戳为 0。TF 审计为 `/home/robot/cmr-p2-validation-KnOMn2/resume-20261212/release-native-r3/tf-audit.json`。

最新九轮综合矩阵为 1/9。失败轮次均由 P1 记录 `input_health_failed`。Gate 接收年龄实测 129–175 ms，原判据为小于 100 ms。宿主机记录 11:40 合盖进入睡眠，12:12 完全唤醒。该区间保留实际输入健康、日志与袋证据。首个失败轮次的 Mission 日志为 `p104_20261103_g01d_d1048d2f8335/logs/mission.log`。三轮长稳尚未启动。

用户请求暂停后，当前采集 Runner 与队列均已退出。迎面场景的袋有效并有十段完整计划窗口，清理退出 3 保留为未通过。横穿十段已通过本轮采集。精确复验入口、源码指纹、模型、原包账目和退出码见 `/home/robot/commercial_mobile_robot/evidence/p2/p2-04-05/p204205_20261212_resume/PAUSE.md`。
