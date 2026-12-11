# R2-E：跨本体重定向失败归因与消融（2026-12-08）

**状态：** `BASELINE_REPRODUCED / REAL_VENDOR_MODEL_ANALYSIS_PASS / KINEMATIC_SENSITIVITY_PASS / IK_ABLATION_PASS / FRAME_MAPPING_ANALYSIS_PASS / PASS_WITH_LIMITATIONS / PHYSICAL_MOTION_NOT_RUN`。
本报告只分析 2026-12-08 一次短时、时间相关的 41 组真实 JetRover 观测及 π₀.₅-LIBERO 模型响应。动作转换、反事实关节状态与 IK 仅在 CPU 上运行；没有机器人执行、RJ45 成功率测量或物理坐标标定。

## 输入、身份及重放

- 实验冻结代码：`c30dafb6d6c20d40b242c6b6bdcf02fb41292c61`；R2-E 起点 HEAD：`6168aa58fcb4420234ec9d4bea30d8536ac4a624`。
- 原始数据在 JetRover 仓库外：`/home/ubuntu/zsy_projects/data/experiments/r17_live_20261208/run_20261208T070151Z_252e7e2e05a9403fb674accbb0c99d4e/`。逐一核对 41 个 Observation、41 个官方策略 HTTP 响应、41 个 Shadow 文件的 Request ID、序号、反馈序号、名义 q0、完整 `[10,7]`、模型身份与两模式动作。原始响应 JSONL SHA256 为 `dc4b3f684a1d527bedb1a30fa7ecf935ad3352c892dcbc03f486f147ab8bcb51`；83 个输入文件的排序清单哈希为 `4710f5dbd39adeaa9966c699e6230cd043e3b984b94652e552a63a79ce4514e2`。完整逐文件哈希、Request ID 与原始 Pulse 保留在仓库外的 R2-E `analysis.json`，公开结果仅保留哈希化 Request ID，不复制相机图像。
- 实际厂商 Xacro 展开 URDF SHA256：`47f65164e846490d5ca99ee4e3c6d88ff0902f9b976f73ac6978b99c10248851`；模型配置 SHA256：`0028f14160dc6bbf1dec0671c681961ebc46eedc0e0e7bd0c3d45c0ca5800b78`。JetRover ROS2 Humble `/usr/bin/python3`、实际 PyKDL FK 与 SciPy bounded least-squares；没有替代机器人模型。
- R2-E 分析脚本 SHA256：`3b2810478801edda16021307b576431fb7c7f6b04702c1322cba428fce504e41`；提交后的 Git SHA 以本报告所在 Git commit 为准。实际计算使用该脚本与上述模型和输入身份。
- 冻结 IK：位置容差 5 mm、姿态容差 0.10 rad，位置/姿态/连续性权重 `1/.02/.001`，`max_nfev=150`，实际 q0，`source_T0=FK(q0)`、源/目标基座映射单位阵、`T_ee_tcp=I`，均为**未标定研究假设**。Workspace/碰撞检查为 `NOT_CHECKED`。

逐请求重放两模式的完成步数、首次失败索引和失败原因，均与原 Shadow 一致：**6/41 完整 10 步，32/41 在第 0 步拒绝，2/41 在第 5 步，1/41 在第 7 步**。14.6% 是离线假设轨迹完整展开率，绝非真实网线拔出成功率。逐步残差、候选关节、限位裕度、优化器终止码及耗时见仓库外 `analysis.json`；可公开逐例表见 [per_case.csv](results/r2e_20261208/per_case.csv)。

## E1：首步失败归因

基线首步 9/41 被接受，32/41 被拒绝；其中 31 个失败只有 `POSITION_RESIDUAL_EXCEEDED`，1 个同时超出姿态容差。通过组首步平移增量中位数 **4.87 mm**，拒绝组 **23.71 mm**；对应位置残差中位数 **1.11 mm** 与 **11.37 mm**。拒绝组位置残差范围 **5.34–20.52 mm**；优化器仅用 **5–8 次**目标求值，没有出现 150 次预算耗尽。两组来自同一次短时连续实验，动作幅度与拒绝相关，但不能独立证明“大动作必然失败”。失败候选的平均位置偏差以基座 Y 方向约 **-10.8 mm** 为主；这只描述本次目标和合成帧假设。

六个可追溯案例（典型首步拒绝、最大误差、最接近 5 mm 判据、完整十步、第 5 步及第 7 步拒绝）在 [selected_cases.json](results/r2e_20261208/selected_cases.json)，含原动作、q0、FK/目标位置、残差和关节裕度；原 Request ID 可由仓库外逐文件哈希清单定位。

## E2：初始状态与 joint3 限位

41 个真实反馈换算的 q0 几乎不变：joint3 名义角度 **2.0525–2.0651 rad**，距 URDF 上限仅 **0.0249–0.0375 rad**；整个 41 样本集不能用于可靠估计不同物理姿态的因果效应。首步失败候选有 **20/32** 的 joint3 到求解边界，通过候选有 **2/9**；说明限位参与当前局部最优，但不能据此证明全局不可达。

在**固定原目标及连续性锚点**下，改变数值 IK seed（原 seed、joint3 内移 0.20 rad、半程向关节范围中心、固定随机扰动）均为 **9/41** 首步通过。反事实地改变 q0、以对应真实厂商 FK 重新构造目标时，joint3 向限位内移 0.20 rad 得 **12/41** 首步通过、**8/41** 完整；半程向中心为 **10/41、8/41**，有界随机扰动为 **10/41、7/41**。这些配置没有在实机达到，且目标也随姿态改变；因此不等于改进了原始固定目标的求解。

## E3：IK 目标、阈值与数值稳定性

保持 5 mm 位置容差，`position_only` 首步 **41/41** 通过；但 **29/41** 首步候选的姿态误差超过原 0.10 rad，姿态误差中位数约 **0.172 rad**。十步展开 `source_faithful` **38/41**、`tool_local` **28/41** 完整；二者都只表示位置判据通过，不能称为完整位姿任务成功。这个差异直接显示位置与姿态目标竞争、以及逐步姿态漂移。

固定原始 5 mm/0.10 rad 验收：姿态目标权重从 `.02` 降至 `.005`，首步通过从 **9/41→17/41**；增至 `.10` 则 **6/41**。连续性权重置零仍 **9/41**。预算 30、150、300 均 **9/41**，没有优化未收敛案例。多 seed 也未增加通过数。这些证据不支持“求解预算太小或初始 seed 是主要瓶颈”；但不构成全局不可达证明。

仅对**同一批已求出的候选重新判定**，位置容差 3/5/10/20 mm、姿态容差固定 0.10 rad，首步通过为 **6/9/18/40**。放宽阈值只是更改标签，并未减少物理误差；完整阈值网格见 [summary.json](results/r2e_20261208/summary.json)。原 5 mm 基线保持不变。

## E4：坐标映射为何看起来相同

`source_faithful` 将源基座平移和旋转增量经假设的基座旋转映射到目标基座；`tool_local` 将源增量表达在源 TCP 局部坐标，再由目标 TCP 朝向表达。若 `source_T0` 与目标当前 TCP 朝向相同、映射为单位阵，则**首步数学上等价**；真实 41 组首步目标位置差小于数值精度。后续 IK 不能完美跟踪时，两模式逐步目标会分离：本次重放后续目标位置最大差约 **3.10 mm**，但原加权 IK 的拒绝索引及原因仍一致。不能由同一通过分布推断两种模式一般等价。

采用实际厂商 FK/IK、真实首个模型动作，但**合成帧**：源朝向额外旋转 90° 后两模式目标位置差 **33.43 mm**、姿态差 **0.067 rad**；基座映射旋转 90° 得 **26.59 mm/0.071 rad**；TCP 相对 EE 旋转 45° 得 **12.45 mm/0.038 rad**。这些值是表示敏感性，不是 Panda↔JetRover 外参或真实 TCP 测量。

## E5：证据分级与 R3 决策

| 候选原因 | 证据与对照 | 当前结论 |
| --- | --- | --- |
| `SOURCE_ACTION_MAGNITUDE` | 拒绝组平移增量中位 23.71 mm，通过组 4.87 mm | 有明显关联；同一次时间相关序列无法单独归因 |
| `INITIAL_CONFIGURATION_LIMIT` | joint3 起点接近上限；20/32 失败候选触边；反事实内移使首步 +3 | 有贡献，非 32 次失败的充分解释 |
| `POSITION_ORIENTATION_CONFLICT` | Position-only 首步 41/41，但 29/41 姿态超限；姿态权重改变通过数 | 当前最强的可操作解释；放弃姿态不能当成正式成功 |
| `SOLVER_INITIALIZATION_OR_BUDGET` | 多 seed、30/150/300 次预算均 9/41，全部优化器报告成功 | 不是本次主要限制；仍无全局最优保证 |
| `FRAME_MAPPING_ASSUMPTION` | 原首步退化等价；合成旋转使目标相差 12–33 mm | 未标定帧是外推真实执行的阻塞，不是原首步模式差异原因 |
| `ACCEPTANCE_THRESHOLD_EFFECT` | 5→10 mm 重标记 9→18，无重求解 | 判据敏感；不可当算法改进 |
| `UNRESOLVED` | 真实 RJ45 TCP、Panda 末端位姿、时序、物理关节标定缺失 | 无法从 41 组证明严格运动学不可达或任务成功率 |

**R3 优先级：**以现有加权 IK、position-only、5 mm 固定判据为对照，优先研究**五自由度任务空间投影和任务轴约束**，在 IDC 插拔方向上保留必要的位置/姿态分量，并对非关键姿态作可解释松弛。随后研究已测 TCP/基座映射与工作空间/碰撞约束；再讨论轨迹连续性。优化器 seed/预算可列为工程检查项，不能从本轮包装成论文创新。训练动作时间间隔仍未确认；固定 LIBERO 配置不使用 State 数值条件化的结论已由 R1.6 源码与固定噪声实验确认。真实反馈仍用于本地 FK/重定向。任何离线候选都不具备执行权限。

## 复现、图表与验收

在 JetRover 仓库根目录执行 `bash workspace_analysis/experiments/run_r2e_on_jetrover.sh --stage baseline`，仅重放原始基线；加 `--stage full --public-output docs/model_adaptation/results/r2e_20261208` 可重做全套分析。固定随机种子 `20261208`，完整逐步结果写仓库外 `/home/ubuntu/zsy_projects/data/experiments/r2e_20261208/analysis.json`。测试命令 `bash workspace_analysis/experiments/test_r2e_on_jetrover.sh`：R2-E 定向、既有 R2 和厂商模型 integration **57 passed**；另 core 组 **15 passed**。分析脚本不导出可执行 `RobotActionChunk`，也不连接 ROS 控制器。

六张 [研究图表](results/r2e_20261208/) 分别展示首步误差、源平移与误差、q0 限位裕度、两 IK 目标、反事实 q0、合成坐标模式差异。所有图的单位、41 组同源性、5 mm/0.10 rad 判据及合成假设已标注。云端运行的服务仍可能是正式实验冻结 SHA；本轮未重启或调用 GPU。当前机器人运行服务和 Git HEAD 不应混同。
