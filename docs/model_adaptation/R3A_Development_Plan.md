# R3-A 开发计划与技术选型

VLA Action Retargeting & Horizon-aware IK \| JetRover 5-DoF \| Offline Research

文档版本：v1.0 日期：2026-12-09 当前分支：feat/real-operation-pipeline

开发基线：e3b919a638d7a2ebfb8a2b80efd1aac1d3cca4d4

用途：交给 Codex 的实现计划与技术决策依据；本文件不代表 R3-A 已完成。

## 1. 目标、范围与现有证据

目标：将冻结 π₀.₅-LIBERO 原生 `[10,7]` 动作序列，转换为 JetRover 五自由度机械臂的 `[10,5]` 离线候选关节轨迹（夹爪命令独立保留），研究整段连续性与任务关键姿态约束。优先保留 VLA 运动意图，不通过随意放宽阈值制造“成功率”。

### 1.1 已有基础

- R1.6：官方 checkpoint 在 RTX 5090 上完成真实推理，输出 `[10,7]`；R1.7-Live：41/41 次有效请求成功返回原生动作。

- R2：已实现源控制器语义解析、厂商 URDF + PyKDL FK、逐步有界 IK 和 Source-faithful / Tool-local 转换。

- R2-E：41次基线精确复现；加权 IK 完整 10 步 6/41，首步 9/41；Position-only 首步 41/41，但 29/41 姿态超原 0.10 rad 判据。

- 41次数据来自短时相关序列，不能视为41次独立实机操作，更不代表 RJ45 插拔成功率。

### 1.2 本轮不做

- 不修改云端 VLA 权重、输入侧 State Adapter、驱动、RRC 串口持有者、执行服务或 /v1/infer 门控。

- 不启动原厂完整 bringup 或 init_pose；不向真实机械臂发布轨迹。

- 不宣称已完成 RJ45 TCP / 网口坐标标定、碰撞验证、物理速度约束或任务成功率。

## 2. 技术选型（已提前收敛）

| **技术模块**        | **选型**                                            | **原因 / 边界**                                      |
|---------------------|-----------------------------------------------------|------------------------------------------------------|
| 机器人 FK / URDF    | 沿用 workspace_analysis.robot.model + PyKDL         | 复用真实厂商模型与现有通过测试；不平行重建运动学。   |
| 整段优化器          | SciPy scipy.optimize.least_squares(method="trf")    | 现有环境已用；可对50个关节变量做有界非线性最小二乘。 |
| 显式非线性约束      | 备选 SciPy minimize(SLSQP / trust-constr)           | 仅在硬约束确有必要、软惩罚无法满足时评估。           |
| 雅可比 / 性能       | 先有限差分 + Jacobian sparsity；再考虑 PyKDL 雅可比 | 先验证数值正确性与耗时，避免未经核对即拼接解析导数。 |
| 任务约束            | 任务轴误差、横向偏差、卡扣方向、姿态有界松弛        | 合成几何显式标记；独立验收每一项。                   |
| 碰撞与环境          | 本轮 NOT_CHECKED；后续 MoveIt 2 Planning Scene      | 不将“URDF 可达”误写成“全臂无碰撞”。                  |
| 学习式模型 / 新框架 | 暂不采用 Diffusion / CasADi / IPOPT                 | 增加依赖与训练成本，且非 R3-A 最小验证所需。         |

## 3. 方法设计与核心技术原则

决策变量 Q = \[q1, …, q10\] ∈ R^(10×5)，q0 来自一次已校验的真实反馈；夹爪不进入五关节 IK。

基础目标：每步末端位置误差、SO(3) 朝向误差、相邻关节差分、二阶关节差分的加权最小二乘。关节上下限来自 URDF，并在求解后独立检查。

关键设计：先根据 source_action.py 的已验证 OSC_POSE 语义，构造并冻结整段末端参考目标；再优化关节候选。不要在优化器每次评价残差时重新把“当前候选 FK”当作参考生成器，导致目标漂移。

Position / Orientation / Joint Difference 单位不同，应先使用固定、公开的尺度归一化，再设定权重。原始 R2 的 5 mm 和 0.10 rad 验收阈值必须原样保留，新增任务指标另外报告。

连续性仅按动作索引度量；因为训练动作时间间隔未核验，不称其为实际角速度、加速度或安全时间参数。

### 3.1 任务关键约束表示

- 任务轴：对齐真实或合成插入方向 a_port 与夹具轴 a_tool，报告夹角（° / rad），同时区分正反向。

- 横向误差：将 TCP 相对网口的误差投影到插入轴法平面；单独报告沿轴位移。

- 卡扣朝向：对绕插入轴的剩余旋转建立明确的夹具特征向量定义；不得一律把轴向 roll 视为可自由旋转。

- 范围式松弛：某些方向可使用可解释的容差区间，任务关键方向采用严格独立验收。合成场景只能标注 SYNTHETIC。

## 4. 分阶段开发任务与停机点

| **阶段**      | **Codex 具体任务**                                                                  | **验收 / 停止条件**                                        |
|---------------|-------------------------------------------------------------------------------------|------------------------------------------------------------|
| S0 基线复现   | 复用 R2-E 原始41组数据、冻结 URDF 与哈希；生成逐例对照结果。                        | 精确复现6/41、32首步拒绝及其余失败分布；不通过则先排错。   |
| S1 Horizon IK | 单独新增 horizon 求解器/配置；输入 `[10,7]`、q0，输出 `[10,5]` 候选和所有中间诊断。 | 10步统一优化、硬关节限位、独立 FK 复查；保留 R2 不改。     |
| S2 任务约束   | 构造可验证的合成网口/任务轴测试；实现轴、横向、卡扣方向的分量化误差及范围容差。     | 对照有约束、无约束和位置优先；明确异常及不可行。           |
| S3 评估交付   | 41组回放 + 预先固定合成几何 + 消融与计时；新增测试、报告和图表。                    | 指标完整、复现实验、两端 GitHub SHA 可核验；不执行机械臂。 |

## 5. 实验与评价指标

固定源数据、URDF、初始 q0、算法参数、随机种子和输入哈希；使用相同输入比较三大基线：①R2 Weighted IK，②R2 Position-only，③R3 Horizon-aware / Task-aware。

| **评价维度** | **必须报告**                                                                   |
|--------------|--------------------------------------------------------------------------------|
| 任务运动     | 每步位置误差、完整姿态误差、任务轴角度、横向误差、卡扣方向偏差。               |
| 关节连续性   | 相邻关节变化 L2 / max，二阶差分；关节最小裕度。                                |
| 求解特性     | 收敛标志、迭代 / 函数调用数、耗时均值和P95、首步失败原因。                     |
| 轨迹完整性   | 按不变验收判据的完成比例；可接受的任务轴标准单独公布。                         |
| 真实性与安全 | calibration_status、collision/workspace NOT_CHECKED、physical_motion_not_run。 |

重要：只放宽阈值导致标签上升，不能视为算法改进。整段优化可在局部牺牲原VLA位姿，但必须量化动作意图保真与任务约束是否改善。

## 6. 工程目录建议与交付

保留：workspace_analysis/src/workspace_analysis/retargeting/reference_ik.py、pipeline.py、source_action.py，以及现有R2-E输入与测试。

新增建议：retargeting/horizon_ik.py、retargeting/task_constraints.py；experiments/run_r3a_horizon.py；tests/test_r3a_horizon.py。具体名称可按仓库当前规范轻微调整。

输出：docs/model_adaptation/09_R3A_Horizon_Aware_Retargeting.md；`docs/model_adaptation/results/r3a_<run_date>/`（只放脱敏、可公开摘要）。

原始图片与真实硬件日志留在小车仓库外；保存输入身份及逐请求结果。最后 Git commit/push 到 feat/real-operation-pipeline，安全快进另一端，核验 GitHub / JetRover / AutoDL HEAD。

## 7. 验收风险与未来独立任务

- 高风险①：整体参考轨迹在现有合成帧和未测 TCP 下可能不具备实际任务意义；不得声称完成 IDC 任务。

- 高风险②：联合优化10×5变量需要多次 FK，先计时并检查雅可比，再优化性能；不得预先声称实时运行。

- 高风险③：最小二乘中的软惩罚不等于硬约束；对违反关键任务容差的候选必须拒绝。

- 高风险④：只有关节端点可行不足以证明插值轨迹无碰撞；真实轨迹检查留待有场景模型和独立安全验收。

- 未来独立任务：静态标定 RJ45 TCP / 网口位姿、相机外参、实际时间语义、MoveIt 2 碰撞环境、现场实机执行授权。

## 8. 相关文献与技术文档

**RelaxedIK — RSS 2018：**连续 IK、姿态松弛、平滑和可行性；不是本项目可以直接宣称的新颖性。  
https://graphics.cs.wisc.edu/Papers/2018/RMG18a/

**RangedIK — ICRA 2023：**有范围的目标约束、可解释的姿态松弛。  
https://graphics.cs.wisc.edu/Papers/2023/WPRG23/

**TrajOpt — IJRR 2014：**轨迹整体优化及连续碰撞约束的先行研究。  
https://escholarship.org/uc/item/6km506db

**SciPy least_squares：**有边界的非线性最小二乘、稀疏雅可比。  
https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.least_squares.html

**SciPy NonlinearConstraint：**后续需要显式非线性约束时的备选接口。  
https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.NonlinearConstraint.html

**MoveIt 2 Humble Planning Scene：**后续环境碰撞与全臂安全检查。  
https://moveit.picknik.ai/humble/doc/examples/planning_scene/planning_scene_tutorial.html
