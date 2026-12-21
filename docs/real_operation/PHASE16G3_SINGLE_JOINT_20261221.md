# Phase 1.6-G3 单关节实验 · 2026-12-21

**A1 实际运动后保护停止，未完成整段。其余三段未发送。**

## 来源与控制语义

JetRover 分支 feat/real-operation-pipeline，基线 379f2e3。重启后原厂服务占用串口，授权恢复 1208 增强驱动，独立启动原厂 ServoManager 和相机，未启动整车 bringup。车端目录 ~/zsy_projects/data/experiments/phase16g3_ZeGaP6，原始 8767 记录 vision/events.jsonl。原始帧与用户名凭据不发布。

ArmInterface.move_joint 仅发布指定 ID 和 Pulse，秒数为 float。controller_manager 在 pulse 模式只选择已连接 ID，ServoManager 将时长限制在 0.02–30 s、位置取整并限制在 0–1000，更新的是目标缓存。驱动 set_bus_servo_position 传给 SDK，int(duration*1000) 的低、高字节和位置依次打包，6 s 对应 6000 ms（70 17 十六进制小端）。该链路没有主机插值，不能据此证明固件插值、实际起步或到达时刻。运行版本只缓存反馈查询的 TX 字节，没有逐运动命令线级抓包。G2 有命令与转发目标，未记录回显时长；G3 同时记录两个时长。没有观测到其他控制源不代表已排除所有固件行为。

## 既有 G_pilot

同一条 6 秒三轴命令，sent_ns 2438246744200。下表端点取同步五帧中位数。持续变化定义为连续三帧沿命令方向至少 2 Pulse，时间取第一帧。首次变化可能为噪声。G2 无单轴应答时间时使用组末时间。

|关节|起点→目标|端点|首次变化 s|持续变化 s|最大 Pulse|完成率|
|---|---|---|---|---|---|---|
|J2|764→757|759|3.20|3.70|764|71.4%|
|J3|10→24|14|2.31|4.21|16|28.6%|
|J4|219→213|214|0.015|2.61|220|83.3%|

监督器约 6.33 s 判稳。[原实验复算](experiments/phase16g3_20261221/G2/metrics.json)不作为单关节结果，也不将同一视觉位移分摊至三个关节。

## 本轮批次与保护停止

**下发 1 条，完整到时 0 条，未执行 3 条。** [现场审核计划](experiments/phase16g3_20261221/planA.json) eaa2a495，1,203 组新鲜静态反馈通过。[七个主链网格及连杆原点扫掠](experiments/phase16g3_20261221/previewA.json)为名义几何预演，不含完整夹爪及线缆。相对命令从末次真实反馈构造，只下发一个 ID，其他关节不重新写入。复用 phase1_batch → execute_segment → ArmInterface；逐段核对当前轨迹与固定审核路径、真实状态与停止条件。没有新增串口通道或控制补偿。

|段|审核位置 Pulse|时长|实际状态|
|---|---|---|---|
|A1 J1|498→528|6 s|新鲜起点 497→527，3.802 s 保护停止于 513|
|A2 J4|218→248|6 s|未发|
|A3 J3|15→45|6 s|未发|
|A4 J2|764→734|6 s|未发|

发送时刻 854663780041 ns（主机单调时钟）。回显与转发各一次，均为 ID 1、527 Pulse、6.0 秒。未见覆盖命令。J1 首次读数变化 0.077 s，持续正向起步约 0.978 s，最大 513，未发生目标超调。相对发令起点 +16，进度 53.3%，尚差 14 Pulse（46.7%）。这不是完整动作跟踪误差。停止后 1.6 s 内 J1 极差 0，无法给出正常运行的稳定时间。运动前五帧中位数为 498，按两端中位数差为 +15 Pulse。其余五路端点中位数均无变化。

![运动与保护停止](experiments/phase16g3_20261221/A/incident.png)

[原始事件](experiments/phase16g3_20261221/A/events.jsonl) · [同步原始应答和光学记录](experiments/phase16g3_20261221/A/sync.jsonl) · [指标](experiments/phase16g3_20261221/A/metrics.json) · [Pulse 跟踪](experiments/phase16g3_20261221/A/tracking.png) · [中断进度图](experiments/phase16g3_20261221/A/comparisons.png)

非命令关节 J4 发令时为 217，动态上界 222。组 340534179758 的原始应答 040500df00 为 223，触发 phase1_supervised.execute_segment 的 unexpected excursion。程序调用全臂 STOP，未回位。前后 218→217→223→218→217，响应至 STOP 日志相差 16.81 ms，不能等同物理制动时间。此时 J1 距下一段审核起点 528 差 15，超过走廊 12，不能沿用原计划。此前视觉记录器两次错误在发令前约 177 秒，不在本段时间窗内。

## 视觉、假设和决策

[事件附近](experiments/phase16g3_20261221/A/incident.json)前后 −11.51/+23.31 ms 两帧相差 0.070 px、0.063 mm。若仅 J4 增加 6 Pulse，名义腕相机光心位移 2.99 mm，假设锚点偏移上界 50 mm 时外壳约 1.74–4.25 mm。瞬时数据更像孤立读数异常，但曝光时刻、丢帧及未标定锚点限制了结论，不能排除短时机械运动。没有修改保护。

同步窗口 116/118 帧有三维点，最大空窗 211.29 ms，超过 200 ms 判据，完整动态对照无效。端点参考值为外壳相机系 [+0.891,−3.188,+2.000] mm，模长 3.868 mm；名义 TCP 基座系 [−0.149,+6.474,0] mm，模长 6.476 mm。手眼光心预测 6.661 mm，50 mm 偏移假设下锚点模长 3.52–9.80 mm。无法据此独立确认 J1 角度。PHYSICAL_TCP_UNMEASURED。停止约 206 秒后观察到跟踪丢失，仅重新启动 8767 记录器，after/events.jsonl 为新锚点，不跨记录比较。双相机及控制器[复核](experiments/phase16g3_20261221/after.json)通过。

[历史 J1 样本](experiments/phase16g3_20261221/historical_j1.json)仅选真实转发了单一目标且有 settled 的段。8、9、12、42 Pulse 分别到达 4、5、7、35，残差 4、4、5、7，完成率 50%、55.6%、58.3%、83.3%。[幅度及误差图](experiments/phase16g3_20261221/historical.png)标明速度。历史段取监督结束帧，与 G3 的五帧中位数定义不同。起点、接近方向和速度不匹配，不能区分 H1 固定偏差、H2 比例和 H3 混合模型。H4 速度、H5 区域、H6 回差都缺匹配对照。未拟合参数。无证据要求换件。

不继续 E1–E5。先复核 J4 接头和线束，独立同步监测 J4 角度和供电，检验未命令轴偏移是否为真实运动；避免把运动中尖峰当作静态特例。待异常处理后重新规划当前构型的独立批次，先取得完整单轴对照。未做反向预定位、50 Pulse 或速度试验。

## 复现

以保存的 A/events.jsonl 和 A/sync.jsonl 为输入，使用 12 月 2 日合并手眼解 calibration.json 运行 python3 -m deployment.local.analyze_phase16g3 EVENTS SYNC CALIBRATION OUTPUT。G3 接口示例见 [requestA](experiments/phase16g3_20261221/requestA.json)，旧起点及批准不可复用。定向回归 184 项通过。
