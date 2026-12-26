# Phase 1.8 · 从观测到策略评价

|阶段|依赖与验收|2026-12-24 结果|
|---|---|---|
|[A](13_Phase18_CPU_20261222.md)|独立双图、真实反馈、CPU 协议往返|基础通过，15 组采集、2 次 Mock|
|[B](14_Phase18B_Real_Dual_GPU.md)|冻结资产、GPU、回放一致，20 组实时双图返回有限动作|完成，原图 8 组、轻量 20 组，延迟不足以快速闭环|
|[C](15_Phase18C_Policy_Response.md)|固定噪声、重复基线、视觉语言状态对照、离线 IK|完成诊断，双图和语言有响应，状态无响应，完整 IK 0/28|
|D2|固定 RJ45 工位、标定相机和工具，验证方向及接近路径|NOT_RUN，待工位和评价标准确定|

[环境恢复](../DEVELOPMENT_ENVIRONMENT.md) · [恢复脚本](../../deployment/cloud/scripts/pi05_env.sh) · [交互图，下载后打开](results/phase18bc/response.html)

版本管理以一个工作区提交，其他设备核对分支和本地修改后仅快进。真实执行须另行准入。

## D1 与 D2 分开验收

- [D1 临时工位](16_Phase18D1_RJ45_Target_Grounding.md) 已完成真实双图、固定噪声、目标描述、局部干预与离线重定向。未下发动作。
- D2 待正式工位、相机外参、工具和插头 TCP 标定。先验证真实目标位置变化与预测方向的关系，再独立审核非接触运动。

2026-12-25 [D1 固定历史动作构型敏感性](17_Phase18D1_Configuration_Analysis.md) 已完成离线对照。D2 仍待独立空间与工具标定。

## State 与目标响应（P2，支撑任务位姿与轨迹适配）

|阶段|依赖 → 输出|软件验收|现场验收|状态|
|---|---|---|---|---|
|D2|正式工位、标定 → 目标移动响应|同种子反事实及方向统计|真实移动目标，独立非接触审核|BLOCKED|
|E1|固定版本、C → 计算图审计|区分训练、推理及后处理|无需硬件|PLANNED|
|E2|E1、公开权重 → 候选选型|逐项比对训练契约与成本|无需硬件|PLANNED|
|E3|反馈、FK、标定 → robot/task/model state|单位、时间配对、诊断隔离|交 E5|PLANNED|
|E4|E3、历史图像、GPU → S0–7|固定噪声比较三层动作与连续性|无需新运动|NOT_RUN|
|E5|标定、E4 → 实测双图状态对|校验同步及归一化一次|真实观测配对、方向与跨构型验证|NOT_RUN|

## [Phase 1.8-E6 · Training-Free State Conditioning](23_Phase18E6_State_Conditioning.md)

优先于 V4 扩展。E1–4 后续证据见开发状态。现场上线先保全 I6。

|阶段|验收|初始状态|
|---|---|---|
|E6-A Research Design|假设、配对和决策|计划已制定|
|E6-B State Path Activation|源码、开关和真实分词|PLANNED|
|E6-C Frozen Model State Sensitivity|同权重固定噪声 GPU|NOT_RUN|
|E6-D Cross-embodiment State Mapping|几何往返与分布|PLANNED|
|E6-E State Effectiveness Evaluation|幅度、方向及量化前缀|NOT_RUN|
|E6-F Real Observation Validation|标定与同步|NOT_RUN|
|E6-G Closed-loop Validation|现场闭环|NOT_RUN|
|E7 State-conditioned Post-training|条件触发，同预算消融|预留|
