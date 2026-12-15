# Phase 1.3 · 真实反馈诊断和轨迹跟踪（2026-12-15）

车端 JetRover Orin NX / ROS 2 Humble。分支 `feat/real-operation-pipeline`，GitHub fetch 和车端起点均为 `c26c818d3d1c91c0a60792826b4c5e01afd1ea8f`，原工作区干净。复用 [增强反馈候选](VENDOR_FEEDBACK_INTEGRATION.md)、[Phase 1.1](PHASE1_LONG_TRAJECTORY_20261215.md) 和 [Phase 1.2](PHASE12_TRAJECTORY_TRACKING_20261215.md)。所有关节角和 TCP 指标均为实际 Pulse 对应的名义模型估计，没有独立 TCP 标定。

## P0 · 故障定位

- 开始时增强 RRC 子进程自 16:05:16 运行，属于原临时完整服务，独占 /dev/rrc → /dev/ttyACM0。检查入口、Python overlay、进程组、节点、SDK 和反馈模块 SHA，确认增强采集已开，10 Hz、单通道超时 0.1 s。原厂开机服务 inactive。RRC 位于 USB 1-2.1，16:37:10 发生重枚举的相机分支是 1-2.4.2，未观察到 RRC 同步断开。
- init_finish 仍可应答，目标缓存仍更新。首个 get_state 返回 ID1 无效，随后读超时。IMU 和电池均无更新。原始反馈检查连续五轮均为六路 SEND_FAILED，日志中的近期 READ_TIMEOUT 不能完整说明当前故障。SDK 的写异常在事务层被转换为 SEND_FAILED。receiver_error 和 worker_error 均未报告错误，不能据此保证接收线程正常取到数据。
- [短窗口](experiments/phase13_20261215/feedback_recovery/before.json) 0/12 有效。[60.018 秒窗口](experiments/phase13_20261215/feedback_recovery/before_60s.json) 0/86 有效，序号增加，6 次服务查询全部超时。516 次通道记录中 498 次发送失败、18 次等待读锁超时，监视器保留的前 20 个错误细节均为 SerialTimeoutException。无有效样本时 max_valid_gap_ms 等于整个窗口长度，不能当作成功帧的间隔。
- 现场授权后只终止增强 RRC 子进程。17:16:05 收到终止信号，fuser 已空时仍有线程在 tty_wait_until_sent、usb_start_wait_urb，等到 17:16:42 旧进程彻底退出才允许独立启动。17:17:02 单独启动同一 RRC，未执行完整 bringup 或 init_pose。17:17:25 pySerial 在 open → _update_dtr_state → TIOCMBIC 超时，Errno 110，进程退出。内核等待栈包括 usb_control_msg。证据将故障定位到串口写入和 USB 控制传输路径，排除仅有 ROS 发现延迟的解释。具体电气、设备固件或主机控制器原因仍未知。

监视器只订阅真实反馈、状态、IMU、电池并在约 2、12、22、32、42、52 秒调用现有读服务。拒绝无效、错误顺序、缺路和超龄数据，不使用 last_valid 缓存。车端按[现有环境](../DEVELOPMENT_ENVIRONMENT.md)加载原厂工作空间和增强 overlay。只读检查命令为 `python3 -m deployment.local.phase13_feedback --seconds 60 --out <新文件>`，需要已核验身份的唯一驱动。不得同时打开第二个串口。

## P1–P3 · 执行条件

**P0 BLOCKED，P1、P2、P3 NOT_RUN。** 单节点启动失败后，检查到原整车临时服务仍 active，RRC 唯一子进程已退出，原厂开机服务 inactive，/dev/rrc 仍可见但无持有者。没有发送任何臂关节或夹爪位置指令，没有自动回位或启动 GPU。当前实际姿态未知。历史外伸终点只能供故障背景参考。

在恢复确认前不能运行 J3 对照，也没有证据支持新时间系数、固定偏置或额外追赶命令。未生成本轮实体曲线，上一轮 [历史 J3 图](experiments/phase12_20261215/joint3_history.png) 仅说明样本 40 前六步存在同向欠跟踪。后续应先比较同起点同目标、不同指令时间，再比较方向、同速度不同幅度。记录终点残差及指令结束后稳定所需时间，不使用旧实验的实际初态作为运动命令。

|真实运动指标|历史 Local|本轮 Global|
|---|---:|---|
|实体完成、严格任务空间达标、严格关节达标|10/10、4/10、3/10|未执行|
|末步相对自身位姿目标的位置误差|3.92 mm|无实测|
|终点相对同起点离线参考的偏差|39.56 mm|无实测|
|指令时长合计、实测总时长|10.13 s、15.61 s|无实测|

[上次固定参考可行性](experiments/phase12_20261215/global.json)仅为离线对照。上次外伸末值作为假设起点在第九步未过严格 IK，不能重放。后续以新的真实构型生成完整预演，必要时独立规划、审批重新定位；Global 与历史 Local 的起点及时间参数不同则仅能探索性比较。

## P4 · 控制时序（历史回读复核）

![运动指令和实测末段时序](experiments/phase13_20261215/timing_analysis/timing.png)

沿用 [Phase 1.2 外伸](experiments/phase13_20261215/timing_analysis/reach.json) 和 [Phase 1.1 Local](experiments/phase13_20261215/timing_analysis/local.json) 的真实事件日志，未重新下发两条轨迹。数据分别保留输入事件摘要和原始试验 Git 基线。统计从第一次发布至最后一帧稳定反馈，排除审批和启动。

|秒|A 六段外伸|Local 十步|
|---|---:|---:|
|总时长|11.092|15.606|
|控制器指令时间合计|7.227|10.127|
|指令时长结束至稳定采样|3.312|4.433|
|纯段间间隔，含取新状态和规划|0.553|1.046|
|其中新状态服务读取|0.153|0.308|
|其中从读取完成到规划验证日志|0.334|0.612|
|主轴已观测移动区间合计（近似）|5.856|7.097|
|跟踪期服务耗时之和（与指令和等待重叠）|2.771|3.833|
|离线重算单步 IK 三次中位数的合计|0.146|0.235|

只有指令、到期后时间和段间间隔三项可相加。主轴从首次同向变化至少 2 Pulse 到最后一次进入末值 ±2 Pulse 估计移动区间。没有电机侧时间戳，不能断言是纯物理运动时间。跟踪读取每次平均 28.6 / 28.2 ms。历史没有隔离记录在线 IK 和调度器空闲时间，离线计时仅用于比较数量级。主轴在指令到期后才进入末值带的比例为 A 5/6、Local 6/10。

段间间隔即使全部消除，节约也只有约 5.0% / 6.7%。优先量测运动完成和稳定的关系，保留失联停止；确认反馈可靠、端点精度可重复后，再单批比较连续插值。暂不改成流式控制。

## 复核与交付

- 复用增强候选 monitor_readonly 和 vendor_servo_snapshot，未变更 SDK 或开机配置。故障采集后对监视器补充了跨组时间、未来时间及不完整字段检查，保留首次故障窗口原始统计。两次窗口均无一组有效，不受新增过滤影响。
- 数值文件位于同级实验目录。完整原始日志在车端实验目录下。运行 `python3 -m deployment.local.analyze_phase13_timing <事件文件> <阶段> <新输出文件>`。输入分别为 phase12_20261215/A_live/events.jsonl 阶段 witness 和 phase1_long_20261215/live2/events.jsonl 阶段 T3。以 reach.json、local.json 为输入的图表命令为 `python3 -m deployment.local.plot_phase13_timing <时序目录>`。
- 定向回归覆盖 phase1、phase12、phase13，42 项通过，另有 xacro 两个弃用警告。包括错误时序、缺失通道、缓存替代拒绝、时长重叠以及中断轨迹拒绝。
