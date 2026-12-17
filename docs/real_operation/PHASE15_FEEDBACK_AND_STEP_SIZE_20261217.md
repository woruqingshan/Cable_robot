# Phase 1.5 · 增强反馈准入与执行步长对照

2026-12-17，JetRover / Jetson Orin NX / ROS 2 Humble。车端与 GitHub 起点均为 c53d84fad96f6b90869733b62deb3a2d346ae926。接续 [Phase 1.4](PHASE14_ACTION_SPACE_VALIDATION_20261217.md)。

**P0 通信 LIVE_PASS，静止准入 BLOCKED。P1 软件接入已实现，控制态未验证。P2–P6 完成离线对照，实体运动全部 NOT_RUN。** 本轮没有发出任何机械臂、底盘、夹爪位置命令，未启动完整 bringup 或 init_pose。没有使用 GPU、训练、改变权重或自动回位。PHYSICAL_TCP_UNMEASURED。

![四项结果，只有左上图来自现场反馈，其他均为离线结果](experiments/phase15_20261217/overview.png)

## P0 现场

16:38:53 重启。确认原厂 start_app_node.service 独占 /dev/rrc，五次静止查询成功且无外部命令。复核原切换脚本及三份增强包文件哈希。按现场授权，停止原厂整车，核验旧进程退出与设备释放，临时启动单个增强只读节点，10 Hz，每通道超时 0.1 s，无运动订阅。临时 unit 为 idc-rrc-readonly-1797496964.service，PID 6575，/dev/rrc → /dev/ttyACM0。原厂整车 inactive，未改开机配置。实读设备位置限位均 0–1000；仍叠加厂商配置、URDF 与整数回转约束。

[诊断摘要、异常原始载荷、构型、关节余量](experiments/phase15_20261217/diagnostics.json)

|增强只读窗口|有效六路|J1 / J4 超过 3 Pulse 的相邻跳变次数|最大跳变|
|---|---:|---:|---:|
|既有监视器 1|600/600|0 / 10|7|
|既有监视器 2|601/601|5 / 7|5|
|新接入模块 1|601/601|0 / 6|5|
|新接入模块 2|601/601|0 / 9|5|

每个窗口约 60 秒。原始帧和 Pulse 状态按序关联。新模块逐组检查 6 个通道的 ID、命令、返回码、载荷值、外层校验标志、事务时间和状态。两轮均有 IMU 与电池回报，无运动指令。前两轮和后两轮之间还做了腕部相机观察。各轮保留，不筛选窗口。静止门限未通过，因此没有申请或执行可控切换，没有使用中值替代保护读数。

### 独立图像旁证

独立启动 D405 腕部相机，确认设备空闲后使用已有 d405_bringup。约 65 秒取得 1914 帧，1913 帧有可用光流，650 个有效反馈组。降采样至 424×240，以每对相邻图像中特征位移模长中位数表示场景运动。相邻回读区间向前扩 50 ms、向后扩 100 ms，取区间内该统计量最大值。12 个跳变区间的峰值中位数 0.1084 px，其他区间 0.1080 px。没有发现明显同步的全局画面运动。区间可能重叠，只有主机时间近似对齐，腕部视野、帧率及像素灵敏度均有限，不能排除真实抖动或推断物理毫米误差。相机正常退出，未保存或上传图像。

## P1 工程接入

- [phase15_feedback.py](../../deployment/local/phase15_feedback.py) 匹配 raw_feedback、pulse_state、status，复用 Phase 1.3 新鲜度检查。首通道请求须晚于命令发送，跨越发送边界的组不能用于验收。无缓存回退。采集超时、缺号、乱序、错误帧、来源不符均阻断。
- [phase1_batch.py](../../deployment/local/phase1_batch.py) 只在 taskspace 和已识别的增强控制进程组合下选择该数据源，保留原厂路径。两轮连续 60 秒、相同进程与启动身份、窗口时效、IMU、电池、无指令和原始跳变检查。交互审批后重建订阅，仍需重读和重规划。只读模式明确隔离，车端验证 owner() 与 verify_enhanced 均拒绝只读身份。没有验证增强控制态端到端发送、实际停止时延或带载跟踪。
- [phase15_steps.py](../../deployment/local/phase15_steps.py) 支持 total_s 及 sampling。每段检查速度、量化、插值与任务误差，实际起点需要超出计划时间则拒绝，不通过隐式加速满足时间。采样插值不能证明真实全臂安全。

## P2–P5 合成参考试验

[432 条逐候选结果](experiments/phase15_20261217/comparison.jsonl) 使用新模块第二窗口末组 [504,764,15,216,501,505]。J3 向 Pulse 减小只剩 13。初态仅用于离线。72 个定义 × 2 种采样方法 × 3 种分段数。每条 8 秒主动时长，10 / 4 / 2 段分别 0.8 / 2 / 4 秒，名义上限 22 Pulse/s。位置 5 mm，完整姿态 0.10 rad。仅位置模式独立统计。resolve 每种分段重求 IK，shared20 先求 20 个参考点，再选取同一路径节点，保留相同终点。两者均逐 Pulse 并至少按全程 1/20 的间隔复核取整插值。reference_prefix 对应实际求解的参考网格，sampled_prefix 只统计整条参考成功后通过的执行段。离线 pass_ik 未检查现场包络、碰撞与真机跟踪。

|项目|每种方法及每档分段的通过数|说明|
|---|---:|---|
|A 20 mm 位置消融|25/26|−Z 未通过，允许姿态变化|
|A 20 mm 保姿|5/26|轴向 ±X 和 +Z 通过|
|C 固定位置旋转|8/16|基座 X ±5°、基座 Y +5°/+10°、工具 Z ±5°/±10°|
|D +Y 20 mm|1/4|基座 Z −10°、0°、+5°、+10° 的十步独立求解前缀依次 2、4、7、10|

D +10° 的 shared20 结果：

|段长|每段最大关节变化范围|量化终点误差|插值姿态误差峰值|
|---|---|---|---:|
|2 mm|4–5 Pulse|1.214 mm / 0.284°|0.420°|
|5 mm|10–11 Pulse|1.214 mm / 0.284°|0.360°|
|10 mm|21–22 Pulse|1.214 mm / 0.284°|0.299°|

相同终点的误差相同是设计结果。独立求解 10 mm 档的终点残差为 1.376 mm / 0.400°。没有证据说明增大步长能消除反馈跳变或改善实体跟踪。另做单段 +Y 5 mm 位置优先筛查，预计沿向 4.73 mm、侧偏 0.19 mm、姿态变化 2.64°。未执行。

## P6 历史真实 VLA

[41 组固定全局参考结果](experiments/phase15_20261217/fixed_vla.json) 核验历史推理文件哈希，原动作不改，按 source_goal 自起点累计参考，每步从上一取整候选求解。采用未标定的基座对齐和名义末端假设。33 组首步拒绝，序号 40 通过 6 步。只有序号 38 通过 10 步，最大位置误差 2.70 mm，J3 最低 5 Pulse，离整数下界仅 3 Pulse。该结果只评价运动学，没有执行授权或碰撞结论。不同于历史 R2-E 的分步重锚定与历史初态。

## 复现和后续

原始目录在车端 ~/zsy_projects/data/experiments/phase15_20261217_JBP4t6/。w1、w2 使用上轮 phase14_followup_20261217_uUMEDr/monitor.py，静态增强复核保存 observer.json，独立腕部统计保存 wrist.json。环境使用现有 Humble → ros2_ws → 增强 overlay，Python 按仓库源码和 runtime/python 加载，D405 仅在单独子进程加载项目相机 overlay。无需重编译或修改代理。

- 在仓库根目录运行 python3 -m deployment.local.phase15_feedback --readonly NEW.json。该命令只记录只读观测，不能签发运动许可。可控模式需另行现场授权、独立验收和新目录下的两窗口记录。
- 已有数据可通过 python3 -m deployment.local.analyze_phase15 RAW OUT、python3 -m deployment.local.phase15_replay HISTORY OUT、python3 -m deployment.local.plot_phase15 OUT 离线复核。使用新 OUT 路径。HISTORY 指向 12 月 8 日 r17_live 原始运行目录。
- 定向回归覆盖 Phase 1 与增强反馈补丁。无需自动恢复整车。重启后必须重新核对实际持有者与服务。整车 bringup 可能执行 init_pose。
- 下一步先固定相机与标记、提高独立测量灵敏度，检查 J4 反馈、线缆、供电和机械情况。静态连续验收和控制链路重新通过后，再现场审核 +Y 单段 5 mm，随后对比 4×5、2×10、10×2 mm，单独记录主动时长与稳定等待。未满足 FREE_SPACE_RETARGETING_BASELINE_VALIDATED 或 IDC_CONSTRAINED_TASK_VALIDATED。
