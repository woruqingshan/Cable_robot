# R3-A：整段 IK 与任务空间约束（2026-12-09）

**验收边界：** `SOFTWARE_IMPLEMENTED / SYNTHETIC_TEST_PASS / DEFERRED_DATA_UNAVAILABLE / PHYSICAL_MOTION_NOT_RUN`。本轮在 AutoDL CPU 隔离环境开发，不连接 JetRover，不调用 GPU 模型，不产生可执行机器人动作。归档的[正式开发计划](R3A_Development_Plan.md)保持原文；本报告记录离线设备状态下实际完成的工作。

## S0：版本、数据和环境

- 起点分支 `feat/real-operation-pipeline`，AutoDL 与 GitHub 均为 `e3b919a638d7a2ebfb8a2b80efd1aac1d3cca4d4`，工作区原本干净。当前 AutoDL 实例为 `autodl-container-qhgr6l7cf6-20ef0485`，项目 `/root/autodl-tmp/idc-vla/Cable_robot`；`/root/autodl-fs/idc-vla/models/` 下可见 π₀.₅ Base、LIBERO 和 SmolVLA 资产，但未加载或改动。
- 此实例没有 R2-E 的 41 组完整 Observation、Action、Shadow 原始文件，也没有 SHA256 为 `47f65164e846490d5ca99ee4e3c6d88ff0902f9b976f73ac6978b99c10248851` 的厂商展开 URDF、厂商 Xacro 或 PyKDL。现有 R2-E 报告中的 6/41、32/41 等为**历史 JetRover 结果，本轮没有重放**。`R2E_41_REPLAY_PASS` 与 `REAL_VENDOR_MODEL_PASS` 均未取得；状态为 `DEFERRED_DATA_UNAVAILABLE / SYNTHETIC_ONLY`。
- 新建独立 CPU venv `/root/autodl-tmp/idc-vla/venvs/r3a-cpu`，Python 3.12、NumPy 2.2.6、SciPy 1.15.3、pytest 8.3.5、Pydantic 2.11.7、PyYAML 6.0.2、Matplotlib 3.10.7。未改变既有 VLA/GPU 环境及运行服务。独立环境仅为当前 AutoDL 实例，须按下文固定版本重建。
- JetRover 离线由用户明确说明，不再尝试连接；其工作区保持不变，Git 同步 `DEFERRED_JETROVER_OFFLINE`。

## S1：固定十步参考与整段 IK

新增 [`horizon_ik.py`](../../workspace_analysis/src/workspace_analysis/retargeting/horizon_ik.py)。对严格校验的 R1.7 `PolicyActionChunk [10,7]`，复用 R2 的 OSC_POSE 源动作解释和 `source_faithful` / `tool_local` 坐标变换，先按明确的 `synthetic_uncalibrated` 帧假设构造并**冻结** `[10,4,4]` 参考位姿；原生值和夹爪意图独立保留。优化器不会在残差计算时用候选 FK 改写参考目标。

SciPy `least_squares(method="trf")` 同时优化 `[10,5]`，关节上下限为硬边界。残差将位置（5 mm）、旋转（0.10 rad）、一阶关节差与二阶关节差按公开尺度归一化，使用有限差分和显式稀疏依赖。每步输出目标/FK 位姿、位置/朝向残差、关节差、二阶差、关节裕度、求解状态与失败索引。R2 的 **5 mm / 0.10 rad 验收阈值不变**；`position_only` 也保留姿态超限诊断。已有 `ReferencePoseIK`、`retarget_offline` 和源动作解释器未改。相邻差仅按索引计量，训练动作时间间隔仍未知。

若调用者提供既有 Workspace/碰撞检查函数，则对每步候选另行验收并报告；未提供时均为 `NOT_CHECKED`。仅有离散端点检查仍不能证明连续插值安全。输出固定 `offline_only=true / research_only=true / hardware_validated=false`，无 `RobotActionChunk` 或执行权限。

## S2：任务几何与独立判据

新增 [`task_constraints.py`](../../workspace_analysis/src/workspace_analysis/retargeting/task_constraints.py)。`TaskGeometry` 必须显式标为 `SYNTHETIC`：定义网口坐标系、插入轴、夹具轴、卡扣特征方向及容差。报告带正反方向的轴夹角、横向误差向量和范数、沿轴位移、卡扣角与有界轴向姿态松弛量。软惩罚只影响候选求解；最终按轴、横向、卡扣、松弛、5 mm 位置、Workspace/碰撞**逐项独立验收**，不能靠增权或松弛把违反项改称通过。`position_only`、`weighted_orientation` 和 `task_constrained` 为独立配置。

当前合成网口置于单位位姿，插入轴为 +Z，卡扣参考为 +X；这些参数**不是** RJ45 或 JetRover 的实测 TCP/外参。真实任务所需的轴向路径范围、速度、障碍物和夹爪开合物理量也未标定。

## S3：合成对照与消融

[`run_r3a_synthetic.py`](../../workspace_analysis/experiments/run_r3a_synthetic.py) 使用现有 `SyntheticFiveDoF` 测试夹具，在 7 条固定十步目标序列上比较 R2 加权/仅位置、R3 整段加权/仅位置/任务约束，以及关闭平滑、关闭连续性、近零姿态松弛三项消融，共 56 行。R2 采用 R2-E 原有 IK 配置 `1/.02/.001`、150 次求值和原 5 mm/0.10 rad 判据；所有模式使用相同参考目标。输出[逐例 JSON](results/r3a_20261209/synthetic_results.json)、[CSV](results/r3a_20261209/synthetic_metrics.csv)与[对照图](results/r3a_20261209/synthetic_comparison.svg)。所有图表和记录均标注 `SYNTHETIC_ONLY`。

此夹具将前三个关节直接映射为 XYZ、后两个映射为 XY 旋转，关节范围均为 ±0.2 rad；它只用于检验优化行为，**不是**厂商 URDF、PyKDL 或可执行 JetRover 模型。下表为本次结果摘要；位置误差和耗时详见逐例数据。

| 场景 | R2 加权严格通过步数 | R3 整段加权严格通过步数 | R3 任务约束通过步数 | 解释 |
| --- | ---: | ---: | ---: | --- |
| 零增量 | 10 | 10 | 10 | 合成零位符合所有约束 |
| 已知可达 | 10 | 10 | 0 | 网口固定在原点，移动目标与横向任务约束冲突 |
| 超限目标 | 6 | 6 | 0 | 后续目标超出合成关节范围 |
| 五自由度姿态冲突 | 3 | 3 | 10 | 仅合成任务定义允许有界轴向姿态松弛，严格姿态仍失败 |
| 近限位 | 10 | 10 | 0 | 目标可达，但与固定合成网口横向条件不兼容 |
| Zigzag | 10 | 10 | 0 | 连续性损失可测，固定网口条件拒绝横向移动 |
| 目标/网口横向冲突 | 10 | 10 | 0 | 任务惩罚减小横向误差，同时位置误差超过原 5 mm，故拒绝 |

**没有通过本次合成实验证明 R3 优于 R2-E 的 41 组真实动作。** 在该简化夹具上，R2 与 R3 加权的严格通过步数相同；任务模式只改变明确声明的合成任务判据，不能把姿态松弛算成完整位姿成功。关闭平滑/连续性和近零松弛的逐项数值保存在 CSV，墙钟耗时仅是探索性记录，尚不是稳定性能基准。

消融的具体反例：横向冲突目标在 x=30 mm，R3 任务惩罚把横向偏差由 30.0 降至 17.5 mm，却使位置 RMS 由近 0 升至 12.5 mm；两项容差均未满足，仍为拒绝。姿态冲突场景任务条件 10/10，但将允许的轴向松弛从 0.30 rad 缩到近零后变为 0/10。Zigzag 的默认平滑权重使最大二阶关节差仅从约 0.31999 降至 0.31998 rad/index²，不构成有意义的改善；更大权重的单元测试仅证实机制有效，没有用放宽验收阈值制造成功。7 场景的探索性求解墙钟均值/P95：R2 加权约 0.061/0.102 s，R3 整段加权 0.341/0.631 s，R3 任务约束 1.521/4.117 s；这些是当前实例的小样本 CPU 时间，不是实时性能承诺。

## 测试、复现和待补验收

在 AutoDL 仓库根目录，以独立 CPU venv 执行：

```bash
/root/miniconda3/bin/python3.12 -m venv /root/autodl-tmp/idc-vla/venvs/r3a-cpu
/root/autodl-tmp/idc-vla/venvs/r3a-cpu/bin/python -m pip install -r workspace_analysis/experiments/requirements-r3a-cpu.txt
PYTHONPATH="$PWD/workspace_analysis/src:$PWD/vla_protocol/src" /root/autodl-tmp/idc-vla/venvs/r3a-cpu/bin/python -m pytest -q -m core workspace_analysis/tests/test_r3a_horizon.py workspace_analysis/tests/test_r3a_task_constraints.py
PYTHONPATH="$PWD/workspace_analysis/src:$PWD/vla_protocol/src" /root/autodl-tmp/idc-vla/venvs/r3a-cpu/bin/python -m pytest -q -m integration workspace_analysis/tests/test_r2_retargeting.py
/root/autodl-tmp/idc-vla/venvs/r3a-cpu/bin/python workspace_analysis/experiments/run_r3a_synthetic.py --output-dir docs/model_adaptation/results/r3a_20261209
```

**待补项：** 从 JetRover 仓库外恢复 R2-E 原始 41 组输入及排序清单，核对原响应 JSONL 与 83 文件清单哈希、厂商 Xacro 展开 URDF 和模型配置哈希；在隔离 PyKDL 环境先重放冻结 R2-E 基线（6 完整、32 首步拒绝、2 第 5 步、1 第 7 步），然后用**同一组原始十步动作、q0、帧假设和模型**运行 R3 对照。另需测量真实 TCP/网口坐标、物理关节误差、任务轴容差、时间语义，并运行连续路径碰撞验证。以上均 `NOT_RUN`；`PHYSICAL_MOTION_NOT_RUN`。不得将本轮 `[10,5]` 候选发送给机器人。
