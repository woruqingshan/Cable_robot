# Phase 1.8-C · 冻结策略响应

使用首轮真实原图观测 d082faa3118648b3afb553ce681c8286，固定每个种子的 float32 高斯噪声 [10,32]。种子 7、19、41，各 22 次，共 66 次 GPU 推理。除指令组外使用 Lift the gripper above the table.。相同输入重复 L2 全为 0。[完整逐步输出、首步、L1/L2、最大差、源坐标累计增量、旋转向量、夹爪均值](results/phase18bc/response.json) · [离线交互图](results/phase18bc/response.html)。

## 语言

每种子 9 种提示产生 9 个不同 token 摘要。8 个非基准提示在 3 个种子下均改变动作。按源控制器正 Z 向上假设，上移指令累计 Z 分别 −77.79、−158.08、+10.66 mm，下移分别 −91.35、−166.32、−0.25 mm。三组上移均相对更高，但仅一组上下异号。左右的 Y 三组均未异号，且相机左右与源轴未标定。打开、闭合的夹爪均值为 (+0.8,+1)、(−1,−1)、(−1.01,−1.01)，三组均未反号。插线和拔线只是语言对照，未评估接触成功。

## 视觉

三种子相对 V0 的 70 维动作 L2 均值。各通道量纲混合，夹爪翻转对总分影响很大。

|组|变化|均值|
|---|---|---:|
|V1|黑环境图|1.823|
|V2|黑腕图|5.665|
|V3|全黑|3.432|
|V4|仅替换历史环境图|0.878|
|V5|仅替换历史腕图|3.054|
|V6|复制腕图|0.179|

两路均响应。黑图属分布外。真实替换只含一对相似工位观测，V4 跨种子 0.061–2.049，V5 为 0.155–6.058，不能据此推广相机重要性或任务能力。

## State

S0 八维零。S1 使用当前记录名义 FK 的米制位置与旋转向量，双指诊断零。S2、S3、S4 分别相对 S0 改 x 0.1 m、旋转向量 x 0.2 rad、双指 ±0.02 m。S1–4 归一化后相对 S0 的 L2 依次 1.015、0.407、0.231、1.471，动作差全部严格为零。冻结 pi05_libero 设置 discrete_state_input=False，Tokenizer 不离散编码状态。pi0.py 的 state_proj 仅在非 pi05 分支使用，推理仍读取 batch 维度。保留真实状态用于本地 FK、IK 和监督，暂停仅为该 checkpoint 开发高成本八维标定。

## 动作解释

沿用 R2 source_action.interpret_step，对官方七维输出前六通道截至 ±1 并按 0.05 m 和 0.5 rad 缩放，假设源 OSC 控制器，正夹爪闭合。曲线是累计参考增量，姿态按源基坐标左乘，未模拟动力学。JetRover 离线 source_faithful 使用各自真实 q、初始名义 FK、单位基座映射与单位 TCP 假设。轻量组 20 条中 14 条通过 7 步、6 条通过 6 步，完整 0/20。首次拒绝均为 POSITION_RESIDUAL_EXCEEDED，拒绝步位置残差中位 10.05 mm，姿态 0.0311 rad。原图 8 条也均未完整通过。不能由此证明几何不可达。未检查碰撞、未下发动作。保留 checkpoint 作基线，正式工位再做标定、跨场景配对、多种子相反指令、较低延迟及姿态约束对照。

## 复现

完成 B 后，在云端私有 RUN 原子写入 compare.json，包含 id（实时原图 request_id）和 candidate（对应 FK 的 S1 八维），服务输出 result.json 后退出。私下取回到车端 RUN。运行 `python3 -m deployment.local.phase18_analysis RUN OUT` 和 `python3 -m deployment.local.phase18_plot OUT`。三轮目录分别为 RUN/first、RUN/full 和 RUN，使用 phase18_transport RUN OUT 统计。phase18_visual.py RUN CHECKPOINT 在服务器生成私有图，请勿提交。只发布脱敏结果。
