# P1 执行层资源生命周期

## 事件从哪里走

ROS 2 执行器处理 Gate 服务回包、Action 回调和停止观测。ExecutionPort 与 NavigationAdapter 将带身份的 Event 送进 MissionNode 的 sink。sink 把任务交给 Runtime，Runtime 的唯一工作线程拥有 Store 和 SQLite。Store 在事务中调用 `reduce`，提交 Record、事件及 Effect 意图后，`dispatch` 将 Effect 交给执行器侧的有界队列。

`dispatch` 同时发布当前已提交的 Attempt 快照。快照只描述当前身份及它是否能产生运动授权，没有历史列表。进程内 Effect 附带 Store 的 owner epoch。SQLite 的 `operations` 行、Effect ID 格式、历史状态和枚举编号仍可按原格式读取。部分索引 `operations_intent` 让意图读取只经过待派发的行，派发器每次装载一行，依然按 rowid 顺序执行。

| 对象 | 所有者 | 回调如何关联 |
|---|---|---|
| Mission Record、操作意图、审计历史 | Runtime 的 Store | 由进程 epoch、Mission、Operation、Attempt 和已知 Goal UUID 关联 |
| Context、Lease 镜像、Effect 回执 | ExecutionPort 执行器 | Gate 服务回调保留弱端口引用和请求 token，从有界 Pending 表领取请求 |
| 实际运动授权 | 独立 ExecutionGate | run、Gate epoch、owner epoch、Mission、Operation、Attempt、lease 和 challenge |
| Goal、GoalHandle、取消请求 | NavigationAdapter 执行器 | Accepted、Feedback、Result 和取消回调保留弱 Goal 引用 |
| 到达及停稳证据 | MissionNode owner 线程 | 一份当前 Attempt 的窗口，交接期间继续更新 |

## Context 从创建到回收

1. **占用 Attempt。** Store 提交 Send 和 `SEND_PENDING`，ExecutionPort 对照当前快照创建一个 Context。重复 Send 不创建第二个 Context。跨 Attempt 的 Begin 要等较早的 Context 安全释放。
2. **获得有限授权。** Context 先 Inspect Gate。Store 提交 Begin 意图后，ExecutionPort 走挑战及 Begin RPC。Gate 授予 Lease 后，Store 提交 SendAuthorized。ExecutionPort 核对 Lease 剩余有效期、GateState 身份和 generation，随后向 NavigationAdapter 交付一次发送。Gate 独立限制授权期限。
3. **收集执行事实。** NavigationAdapter 从 ROS Action 得到原生 UUID，通过 Accepted 将其送回 Store。Feedback 供审计，Action Result 或明确的未发送/拒绝才解析 Goal。遇到取消、故障或结果，Store 的 Revoke 禁止继续续期和未派发发送，同时启动 Gate 撤权与按 UUID 的 Action 取消。迟到 Accepted 仍绑定原 Attempt 并处理待取消意图。UUID 冲突按原规则锁存，Gate 仍可撤权。
4. **继续供给停车证据。** RevokeAck 本身只证明授权已经撤销。ExecutionPort 继续检验独立 StopReport 的身份、撤销后的窗口、同一 generation、接收新鲜度和源时间新鲜度。WaitHandover 期间 Store 的 Attempt 仍是去程，Context 及 Goal 的终态记录保留。即使报告已经合格，这段证据也可能再次过期，需要继续更新。
5. **由 Store 确认离开旧 Attempt。** 一次合格交接提交新返程 Attempt。安全的取消、失败或返航完成提交终态。恢复路径在失败收尾后提交新的 Retry Attempt，`Recover` 到 `Retry` 之间旧身份仍能刷新停稳证据。这些路径使用原有 ResetLease 意图。执行器等待 Store 快照移出旧身份，并以本地 Goal 终态或未发送事实复核它。
6. **完成 Reset。** 对已经撤权的精确身份，ExecutionPort 在本地停稳证据仍有效时请求 Reset。Gate 还独立验证旧 Goal 已解析、当前路由和时钟合格、身份及 lease 匹配且静止资格仍有效。只有同一 Gate 和时钟 epoch 的合格回包及新的 DISARMED generation 得到观察，才继续回收。短暂的 Reset 未获资格会等待下一份新鲜证据。
7. **回收内存。** 旧 Context 相关的 Gate RPC、Adapter 取消 RPC、本地命令和关键事件必须处理完毕。已经进入 Runtime 的通知只持有 Event 值，由 Store 的身份过滤处理。NavigationAdapter 调用 `stop_callbacks` 解除已解析 GoalHandle 的回调并释放 Goal，随后 ExecutionPort 释放 Context 和其中的 Effect 回执。合格 Reset 完成了旧运动的关闭证明，后续 Begin 仍需要新 Attempt 自己的初始静止资格。

## 回收之后的幂等性

- 打开 Context 的 Send 只能命中 Store 已提交的当前 Attempt 及其 owner epoch。Mission ID 由 SQLite 唯一约束，Operation 区分去返程，重试使用新的 Attempt。旧身份离开快照后，旧 Send 即使带着原始 Effect ID 也开不了 Context。NavigationAdapter 的入口同样核对当前身份，Goal 记录只保留一次发送。
- 非续期 Effect 在活跃 Context 内按 ID 去重。RenewLease 在同一 Attempt 中解析并比较已有格式的 Record Version，只占一个水位。Revoke 用精确身份和独立的发送状态处理，即使它在几个续期之后到达，仍能撤销当前授权。Adapter 通过每个 Goal 的待取消和已发送标记控制实际取消次数。
- Gate 在活跃 Lease 中保存一份 Begin 回执，相同请求复用原期限。撤权、失效或 Reset 清理回执。对应 owner/Gate epoch 内，已授予的 Begin 和合格 Reset 推进 Begin 的请求序号边界。旧请求无法重新换取 challenge 或授权。匹配当前 lease 的 Revoke 仍按身份受理。
- Gate 服务请求超时后撤销本地请求登记，并继续保守收尾。迟到回包没有可领取的 token。Action 的取消通过原来的 `/_action/cancel_goal` 请求精确 UUID，ROS 2 服务客户端允许按 request ID 移除超时请求。取消回执缺失时仍等待原生 Goal 终态。[ROS 2 CancelGoal 合同](https://github.com/ros2/rcl_interfaces/blob/jazzy/action_msgs/srv/CancelGoal.srv) · [rclcpp Client 请求回收](https://github.com/ros2/rclcpp/blob/jazzy/rclcpp/include/rclcpp/client.hpp) · [rclcpp_action 句柄与回调](https://github.com/ros2/rclcpp/blob/jazzy/rclcpp_action/include/rclcpp_action/client.hpp)
- 重启之后，SQLite 把旧的 INTENT、DISPATCHING 保守转为 UNCERTAIN，活动配送暂停。旧 owner epoch 的 Effect 无法打开新执行。Gate 使用新的自身 epoch。未知 Goal、未撤销的 Lease、失效停车证据或未确认的 Reset 会保留阻塞，授权保持禁止。

## 诊断与复核

MissionNode 每 10 秒及正常关闭前输出一条 `MISSION_RESOURCES`。其中 `current` 是当前驻留，`peak` 是同进程峰值，`created` 和 `released` 是累计收支。Navigation 的 Pending RPC 计数指显式 Cancel 请求，原生 Accepted 与 Result 的未决状态体现于 `GOAL_UNRESOLVED`。传输层已剔除、没有交付给应用的旧回包不会增加应用回调计数。

| 保留原因 | 应核对的证据 |
|---|---|
| `GOAL_UNRESOLVED` | Accepted、精确 Cancel 与原生 Result |
| `GATE_RPC` 或 `ACTION_CANCEL_RPC` | 请求 token、应答或有界超时 |
| `LEASE_NOT_REVOKED` | Gate 绑定与 RevokeAck |
| `STOP_NOT_CURRENT` | 独立观测窗口、身份、接收时刻、源时间和 generation |
| `AWAIT_STORE_RELEASE` 或 `STORE_ACTIVE` | 当前 Store Record，包括 WaitHandover 和 Recovering |
| `RESET_PENDING` 或 `RESET_STATE_NOT_CURRENT` | ResetLease 意图、Gate 响应和对应 DISARMED 状态 |
| `EXECUTION_COMMAND`、`EXECUTION_EVENT_OR_SEND`、`NAV_COMMAND` 或 `NAV_EVENT` | 等待本地队列交付的身份记录 |

`GATE_BEGIN_RESOURCES` 显示 Gate 中 Begin 回执的当前占用、峰值、累计回收和拒绝数。内存回收保留 SQLite 的订单、事件、操作历史，磁盘审计空间会随业务积累。Gazebo 实验仍使用有界 Lease 和既有停车阈值，任何关键信息缺失都只能按原策略暂停或失败。
