# R2 — Training-Free LIBERO-to-JetRover 离线动作重定向

> 2026-12-08；起点 `a97fccebb1b3b0c4fa49e7cdcf5f6786b155cec7`，`feat/real-operation-pipeline`。全部结果 `offline_only=true`、`research_only=true`、`hardware_validated=false`。未连接 JetRover，未创建可执行 `RobotActionChunk`，未修改 R1.7 后端、协议或控制器。

## 结论与验收边界

| 项目 | 状态 | 证据与边界 |
| --- | --- | --- |
| R2-A 源动作解释 | `IMPLEMENTED / SOFTWARE_PASS` | 使用完整 R1.7 `PolicyActionChunk`，核验策略、OpenPI、checkpoint、processor、统计、horizon、通道、研究时间来源；保留原值。与 Robosuite v1.4.1 原始函数 22 行数值对照通过。 |
| R2-B 通用参考位姿 IK | `IMPLEMENTED / SOFTWARE_PASS`（合成五自由度夹具） | 使用现有 PyKDL FK 的生产接口、SciPy 有界优化，支持 position-only、加权全姿态与顺序 warm-start；独立判定残差、关节限位及可选 Workspace/碰撞检查。合成夹具**不是** JetRover 模型。 |
| R2-C 十步离线展开 | `IMPLEMENTED / SOFTWARE_PASS`（合成夹具） | 从 q0 的 FK 起步，逐步解释源动作、变换参考位姿、求 IK、复算 FK，并用候选状态推进；首个失败索引保留，十步原值完整保留。仅 `hypothetical_perfect_tracking`。 |
| R1.6/R1.7 真模型动作解释 | `SOFTWARE_PASS` | R1.6 基线、R1.7 单腕复制、离线双图样本均完成十步原生数值解释和范围统计。 |
| R1.6/R1.7 → JetRover URDF IK | `NOT_RUN` | 当前 AutoDL 环境没有 PyKDL、`urdf_parser_py`、xacro 或厂商 JetRover URDF；不以合成 FK 冒充实际机器人可达性。 |
| JetRover 实机 | `NOT_RUN — Deferred by user; JetRover unavailable.` | 本轮不连接或控制机器人。 |

**目前不能回答哪些真实 JetRover 五自由度候选目标可行。**位置、姿态、碰撞与关节连续性对真实机器人须在具备厂商 URDF 的隔离 CPU/ROS2 环境中复算。R2 软件只是提供了可复现、可拒绝的离线接口。

## A. LIBERO 源动作契约

输入是 R1.7 `/v1/inspect` 的完整 `[10,7]` `PolicyActionChunk`，`native_action_space=pi05_libero_osc_pose_native_v1`；processor 为 `official_openpi_pi05_libero_v1`，quantile 统计 SHA256 为 `b3a44bb2810436fb62917decaea58bd4d9110255df527dea21e8fd40c960bd84`，checkpoint `_METADATA` SHA256 为 `303a4e354814928e1d29b75e310f2c1ac7e7e29b62f48395b631045ca1cffc73`，OpenPI revision `c1e40ac360185778c98cf20da2820e22d2d415e7`。错误身份、非完整 horizon、错误统计或非有限值拒绝。R1.6 的报告只有动作数组，不伪造为完整 HTTP 契约；其同源文件哈希先单独核验，再按单步解释。

[Robosuite v1.4.1 OSC 配置](https://github.com/ARISE-Initiative/robosuite/blob/v1.4.1/robosuite/controllers/config/osc_pose.json)将前六维先裁剪到 `[-1,1]`，前三维逐轴缩放为 ±0.05 m，后三维逐轴缩放为 ±0.5 rad；这是 **OSC 控制器输入处理**，不是模型输出天然具有米/弧度单位。[控制器实现](https://github.com/ARISE-Initiative/robosuite/blob/v1.4.1/robosuite/controllers/osc.py)使用当次真实源末端状态设置目标，[位置/旋转工具函数](https://github.com/ARISE-Initiative/robosuite/blob/v1.4.1/robosuite/utils/control_utils.py)分别计算 `p_goal=p_current+Δp_source_base` 与 `R_goal=Exp(Δω_source_base)R_current`。旋转输入为零时，OSC 保留之前的 orientation goal；R2-C 显式传递该值，首步假定等于输入的源初始姿态。源当前末端姿态是形成绝对 goal 的必要条件；R1.7 HTTP 响应并不携带该 Panda 姿态，因此不能仅靠动作数组恢复某次真实 LIBERO 绝对目标。第七维经[PandaGripper](https://github.com/ARISE-Initiative/robosuite/blob/v1.4.1/robosuite/models/grippers/panda_gripper.py)按符号表达意图：负开、正闭、零保持；它不是 JetRover 夹爪 Pulse 或开口宽度。

`SourceActionChunk` 保存原始值，`TaskSpaceDelta` 分开保存裁剪后的前六维和缩放后的源基座平移/轴角；`GripperIntent` 独立输出。没有猜测训练数据真实动作间隔。R1.7 的 `time_offsets_s` 20 Hz 来源是研究占位，不生成可执行时间轨迹。

## B. 通用 JetRover Reference-pose IK

`ReferencePoseIK` 默认只调用既有 `ForwardKinematics(model)`；模型和关节限位来自既有 URDF/Xacro 加载器。输入：`T_base_tcp_target`、按模型顺序的 `q_previous`、明确的 `T_ee_tcp`、求解模式和阈值。输出：五维候选 q、目标与 FK 复算 TCP 矩阵、位置/姿态残差、关节连续性、关节限位及可选 Workspace/碰撞检查状态、失败原因。两种模式：

- `position_only`：优化位置和连续性，仍**报告**姿态误差；接受仅表示位置约束满足。
- `weighted_orientation`：优化位置、全姿态与连续性，且分别通过位置和姿态阈值才接受。五自由度无法满足任意六维目标时返回 `ORIENTATION_RESIDUAL_EXCEEDED` 等明确原因。

默认阈值 5 mm / 0.10 rad 是**研究软件判据**，不是实机安全限幅或物理校准结论。Workspace/碰撞回调未提供时明确 `NOT_CHECKED`；即使候选检查通过，也没有连续路径碰撞证明。没有触碰 P22 专用 `NumericalIK` 与任务网口几何定义。

## C. 离线顺序展开与坐标假设

`retarget_offline()`要求显式 `q0`、`source_T0`、`T_target_base_source_base` 和 `synthetic_uncalibrated` 标记。源每一步从假设当前源姿态构造 goal；目标从上一候选 q 的**既有 FK 复算姿态**构造新 goal，再用 q warm-start 求解。成功步才推进；失败即停止，返回首个失败索引，同时保留完整十步原生动作。未把夹爪意图映射为关节/Pulse。

- `source_faithful`：先按源 OSC 的基座平移与左乘旋转恢复空间增量，再用**显式声明、未标定**的基座对应旋转映射到目标基座。
- `tool_local`：把源空间增量表达在源 TCP 当前局部坐标，再用目标 TCP 当前朝向重表达。两种模式在源/目标朝向不对齐时会给出不同参考位姿；不宣称哪个真实坐标对应已成立。

十步展开假设源与目标都完美追踪上一候选；它不是实机闭环。`T_ee_tcp` 需有独立任务 TCP 测定。手眼初版 `T_link4_camera` 不能替代源/目标基座对应或 RJ45 TCP 标定。

## 实验数据和复现

R1.7 原始 AutoDL 文件 `/root/autodl-tmp/idc-vla/runs/r17_pi05_libero_http.json` SHA256 `002f44c4dda11426dcd1d834b1cc9ec0b805d325961467195f2391e908d7e2be`。仓库只存[最小动作导出](results/r17_r2_action_export.json)，导出 SHA256 `597d7bdb50a385fd41f672c2648c1578dc3f8ddb00459b4873926f2bddc35bcd`，不含模型权重或图像。R1.6 使用既有[探针摘要](results/r16_20261208/model_probe_summary.json)。三组都是真正 π₀.₅-LIBERO GPU 输出，但输入图像/状态为历史或合成诊断数据，**不是 IDC 任务成功证据**；R1.7 双图中的环境图为合成图。

| 输出 | 前六维裁剪数 | 单步最大平移增量范数 | 单步最大轴角范数 | 夹爪意图 |
| --- | ---: | ---: | ---: | --- |
| R1.6 baseline | 0 | 0.04311 m | 0.03940 rad | 10 步 close |
| R1.7 单腕复制 | 0 | 0.04740 m | 0.06097 rad | 10 步 open |
| R1.7 离线双图 | 0 | 0.04016 m | 0.08085 rad | 10 步 close |

完整逐通道范围和 10 步增量范数见[源动作指标](results/r2_20261208/source_action_metrics.json)。数值解释耗时单次约0.09–0.26 ms，仅为无负载 CPU 样本，不是在线服务延迟。没有 JetRover URDF IK 候选、Chunk Completion Rate 或其位置/姿态残差；这些指标为 `NOT_RUN`，不能填入合成夹具值。

在 AutoDL 独立临时目录运行新模块定向测试 `13 passed`（零/单轴/组合、旋转、裁剪、无效输入、合成 FK 目标、姿态不可达、warm-start、十步及失败索引）。用五个固定哈希的 **Robosuite v1.4.1 原文件**提取原函数执行数值对照，22 行输入的缩放和平移最大差均为 0，旋转矩阵最大绝对差 `1.3215e-7`；详见[对照结果](results/r2_20261208/robosuite_reference_comparison.json)。原厂文件保存在仓库外，不复制 Robosuite 控制系统。

复现命令（在含 NumPy/SciPy/Pydantic/Pytest 的 CPU 环境，仓库根目录）：

```bash
export PYTHONPATH="$PWD/workspace_analysis/src:$PWD/vla_protocol/src"
python -m pytest workspace_analysis/tests/test_r2_retargeting.py -q
python workspace_analysis/experiments/r2_offline_actions.py \
  --r16 docs/model_adaptation/results/r16_20261208/model_probe_summary.json \
  --r17 docs/model_adaptation/results/r17_r2_action_export.json \
  --output /tmp/r2_source_action_metrics.json
```

若有单独兼容的 PyKDL/ROS2 CPU 环境与实际厂商 URDF，可在第二条命令加 `--model-config`、`--q0`、`--source-pose`、`--frame-map`、`--ee-tcp`，对两种模式离线求解；所有 4×4 变换及五维 q 均由独立 JSON 文件提供。未标定帧关系必须继续标记 `synthetic_uncalibrated`。R2 当前没有运行这个分支。

## R3 建议与尚未解决问题

先在可用 ROS2/PyKDL 环境加载真实厂商 URDF，固定 `T_ee_tcp`、q0 与可追溯模型哈希，分别报告十步两种模式的位置/姿态残差、失败索引、关节裕度及离散碰撞状态。接着研究在任务关键轴优先级、低自由度姿态松弛、工作空间与碰撞约束之间的可行性权衡；将路径连续安全与真实机器人坐标对应单独验证。源 Panda 当前末端位姿与源/目标帧标定、LIBERO 训练动作时间间隔、RJ45 TCP、JetRover 物理关节标定均仍未知。本轮不进入 R3/R4，也不释放 `/v1/infer` 执行门控。

V12 的逆变换、首步执行和符号夹爪模式见[更新说明](V12_FRAMES.md)。
