# V12 平台验收与参数审查

2026-12-29 · **PASS_WITH_LIMITATIONS**。[独立操作](../../../../VLA_EXPERIMENT_GUIDE.md) · [坐标](../../../V12_FRAMES.md) · [数值](metrics.json)

正式分支的 ba99560 解除 I7 Pulse 窗口，95f8ae4 暴露次数和限制，5f5970d 加入现场决定规范。未操作旧分支。车端独立副本以 ba78aaa 完成运动，常驻服务加载 206ee5f；fd3d037 后续补充固定参考管理、暂停和实时反馈显示，做了固定参考预览，没有再发令。原 ~/jet 保留为 ~/jet.before-v12。没有运行静态实验或预备运动。

## 结果

12 次 GPU 请求包括初始四次预览（冷启动、False + seed 19 + 不同提示、True 两次）、正式六次和最后两次固定参考预览。metrics.json 为前十次脱敏数值。共 5 次五轴发令、5 轮完整闭环、0 次夹爪发令。两个固定参考预览均拒绝越界候选，证实复用相同参考，未做断电重启对照。完整日志、图片和压缩包留在私有目录。

|决策|观测名义 FK mm|目标 J1–5|运动结束反馈 J1–5|
|---|---|---|---|
|1|142.12, 1.47, 325.21|504 669 216 236 500|503 668 216 233 498|
|2|136.68, 0.93, 318.52|502 683 202 233 499|503 681 202 232 498|
|3|131.43, 1.34, 313.81|503 699 184 239 500|502 697 185 235 498|
|4|125.87, 0.84, 308.51|502 715 169 240 500|502 713 170 236 498|
|5|120.22, 0.80, 302.51|503 728 156 239 499|502 726 156 237 498|
|6|115.95, 0.76, 296.91|502 743 145 236 499|路径越界，未发令|

![五轮真实反馈和分段耗时](live.png)

观测与结束反馈时间不同。模型每次给出负 X、负 Z 和正夹爪意图。主方向未反转，末端观测净变化 [−26.18,−0.71,−28.31] mm，模长 38.56 mm。第六步连续目标 [108.32,1.22,292.69] mm，量化路径触发区域保护。反馈 FK 不能证明真实 TCP 位移或接近网线。没有固定视觉的因果对照。回显和转发不等于总线 ACK。

## 时间分解

V11 四次决策平均 RTT 3.068 s，本批六次平均 1.788 s，样本均值下降 41.7%。预览有 3.50 s 的请求。保留双路 PNG、224 pad、独立原图摘要，新增 zlib 传输，约 83 kB/次。单进程常驻，两个输入变换共用策略，直接记录真正消费的变换，复用 SSH 和 ROS，每次 HTTP 请求单建连接。未做同网络随机对照，无法将全部变化归因于压缩或代码。

正式平均采集 1.096 s（含首轮进程启动，中位 0.755 s）、预处理 134 ms、封装压缩 7.6 ms、客户端发起至写完 1.6 ms、服务端读正文 236 ms、解包及双图绑定 22 ms、State 0.8 ms、分词与输入检查 0.7 ms、模型管线扣除输入输出 138 ms、输出转换 0.2 ms、客户端收到响应头后读回 0.5 ms、动作适配 2.4 ms、IK 和路径 53 ms、硬件执行含末端确认 2.76 s。GPU 管线含主机同步，非纯 CUDA 内核。服务端总区间约 400 ms，RTT 剩余 1.389 s 含连接、转发、排队及返回，和服务端读取是主要开销。嵌套时间不要相加。各端用本机单调时钟，不计算未经同步的单向耗时。

## 生效条件

路径以 deployment/local 为根，Y 指 ../config/vla_experiment.yaml。确认列指本次 12 轮批次，不是以后实验的授权。设备与控制保护不可由 YAML 放宽。程序读取设备/配置和 URDF 交集，不声称重新测量了机械极限。

|参数及当前值|来源与作用|确认|
|---|---|---|
|hardware.driver=1208，limits=device_and_urdf|phase1_adapter.ArmMap、jet_manual.plan；五轴设备/配置 0–1000 Pulse，init 500，−0.24°/Pulse，URDF ±2.09 rad，交集整数 2–998；FK 高于基座平面|设备保护|
|arm_pulse 不追加人工窗口|e6/loop.region_for，旧 I7 框 [488,516]、[620,685]、[195,270]、[200,265]、[493,504] 已移除|本次确认|
|workspace.xyz_mm X 110–172，Y −14–16，Z 296–364|Y、phase1_trajectory.review_path，逐 Pulse 和实际反馈均检查，非碰撞模型|本次确认，历史实验框|
|motion.max_mm 10，max_deg 5|Y、e6/demo，映射步和量化步范数|本次确认|
|motion.minimum_s 2，22 Pulse/s，0.02–30 s，向上取 1/8 s|Y、jet_manual.duration、jet_teach.preview，取请求和速度所需较大值；无变化拒绝|2 s 和速率已确认，余为底层|
|strict 0.005 m、0.10 rad|phase1_trajectory.solve，IK 接受且量化误差满足两项|原控制规则|
|cycles 12，preview_cycles 1，prediction_horizon 10，execution_horizon 1|Y、e6/demo，正整数、单步后复采|本次确认 12 与单步|
|model pi05_libero，state_enabled true，seed 7，提示词 Move the gripper towards the yellow Ethernet cable connector.|Y、e6/service，固定 10×32 Gaussian，原 checkpoint 统计、词表、200 token 上限，拒绝截断|本次配置|
|state.adapter E，session_initial，h=0.1 m 每轴|Y、e6/settings，首帧锁定，按 q01–q99 线性映射，分箱 256；不裁物理工作区|E 已确认，h 为历史诊断假设|
|action.adapter E，S=[2.4568,2.9672,6.0803]|source_action.interpret_step，平移 ±0.05 m 除 S，旋转 ±0.5 rad，单位旋转对齐|本次确认，非标定|
|gripper_mode hold，calibrated false，ID10|e6/settings、jet_manual.goal，双指 0 0；binary 需标定且 SET 目标 500–550 Pulse|仅 hold 已确认|
|observation 双图和真实六路；采集超时 20 s，collector_s 600，留档 0.2 Hz|Y、capture_loop、stage1_inspection，控制帧与留档分开，双图主机配对窗 50 ms；硬件同步未证实|采集实现默认|
|motion.max_age_s 15，max_start_delta_pulse 3|Y、e6/demo，最早接收/读取到计划完成，发令锚点与观测差|本批披露|
|anchor 3 组，极差 ≤5 Pulse，fresh_ns 300 ms|jet_manual.anchor/move，最新反馈和发令起点时效|原控制规则|
|首组 5 s，后续 0.45 s，gap_ns 500 ms，状态 500 ms|phase15_feedback.Stream，六路 ID、帧、序号、时间、故障；缺失停批|原控制规则|
|路径 12，reversal 3，excursion 5，gripper 3 Pulse|phase16g4_supervision.raw_decision、jet_manual.move；反向、多轴异常、活动轴超调或保持轴持续同向漂移、夹爪漂移触发停止|原控制规则|
|控制独占、发现 5 s、回显和转发 0.5 s|jet_manual.run/check_paths/move，锁、发布者、订阅者、PID 和外部命令检查|原控制规则|
|结束 +0.3 s 后五组，极差 ≤5、残差 ≤12 Pulse；目标差 ≥10 要进展 ≥3 Pulse；时长 +1.5 s 加末次读取|jet_manual.move，异常请求停止，无自动回位或重试|原控制规则|
|network SSH 回环 19854，请求 130 s，服务收包 20 s，正文 1–7,999,999 B|Y、loop.infer、service，身份、SHA、参考、配置、ID、图像、形状及有限值，异常拒绝|工程默认|
|pause_timeout_s 120，dashboard_port 8768，Mac 18768|Y、demo、dashboard，暂停超时结束；STOP 只能请求停止|工程默认|

## 论文下一步

固定参考与相同双图、prompt、噪声做配对的 True/False 和 A–E 对照。另做不同方向语言指令与多场景对照，报告方向余弦、非接触可执行前缀、限制触发率、重复种子方差及端到端延迟分位数。完成环境外参、TCP、夹爪实测后，再增加独立测量的目标距离变化、姿态误差和失败分类。当前结果只支持本体迁移与方向行为观察，暂不据此认定需要后训练。
