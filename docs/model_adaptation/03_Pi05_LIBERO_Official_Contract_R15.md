# R1.5 — π₀.₅-LIBERO 官方契约与离线验证

> 2026-12-07；`offline_only` / `research_inspection`。冻结源码为 openpi-RLT `c1e40ac360185778c98cf20da2820e22d2d415e7`。本报告不构成 JetRover 运动授权。

> **2026-12-08 R1.6 更正：**R1.5 曾把 `discrete_state_input=False` 解释成“仍走连续状态输入”。这是不成立的推断。固定源码中 tokenizer 此时不接收 State，而 `Pi0.embed_suffix()` 仅在 `not self.pi05` 时创建连续 `state_proj` token；`pi05_libero` 因此没有这两条 State 条件化路径。官方处理器仍读取、归一化并填充八维 State，不能据此声称模型使用了它。GPU 固定噪声实测及详细边界见 [R1.6 报告](04_Pi05_LIBERO_Real_GPU_R16.md)。

## 身份与资产

AutoDL 的 `venvs/pi05` 为 Python 3.11.14、JAX/JAXLIB 0.5.3、LeRobot 0.1.0（锁定 Git revision `0cf864870cf29f4738d3ade893e6fd13fbd7cdb5`）；OpenPI checkout 干净且与上述 revision 一致。2026-12-07 核验时 JAX 仅发现 CPU，`nvidia-smi` 无设备；工作盘约 21 GiB 空闲，长期存储约 177 GiB 空闲。仓库 AutoDL checkout 当时仍为 `2589d5d`，不是本地/GitHub 已知 `b77309b`；未把 checkout 版本当作运行进程版本。

本机只有约 12 GiB 的 **`pi05_base`** 权重；没有 `pi05_libero` checkpoint。官方 LIBERO checkpoint 位于 [`gs://openpi-assets/checkpoints/pi05_libero/`](https://github.com/Physical-Intelligence/openpi/blob/main/examples/libero/README.md)。对象清单显示约 12,439,085,481 字节（11.58 GiB），本轮未下载。只获取其公开的 1,914 字节 [`norm_stats.json`](https://storage.googleapis.com/openpi-assets/checkpoints/pi05_libero/assets/physical-intelligence/libero/norm_stats.json)，SHA256 `b3a44bb2810436fb62917decaea58bd4d9110255df527dea21e8fd40c960bd84`。此哈希识别本次取回的统计文件，**不证明它与尚未下载的权重匹配**。`pi05_base` 的权重或其他机器人统计不能冒充 LIBERO 专用策略。

## 固定源码的契约

以下来自上述 OpenPI revision 的 `training/config.py`、`policies/libero_policy.py`、`policies/policy_config.py`、`policies/policy.py`、`transforms.py` 和 `examples/libero/main.py`；其[官方仓库](https://github.com/Physical-Intelligence/openpi/tree/main/examples/libero)可用于追溯，上述固定 revision 应以本地 checkout 为准。

| 阶段 | 契约 |
| --- | --- |
| 配置 | `pi05_libero`：`Pi0Config(pi05=True, action_horizon=10, discrete_state_input=False)`；模型内部 32 个 action 通道，LeRobot repo `physical-intelligence/libero`，`extra_delta_transform=False`。配置里的 Base `weight_loader` 仅用于微调初始化。 |
| 状态 | `observation/state` 八维：`robot0_eef_pos` 3、`robot0_eef_quat` 转轴角向量 3、`robot0_gripper_qpos` 2。仿真末端位置/朝向处于 world 坐标；位置与两根滑动手指关节的 qpos 用米，轴角用弧度。手指关节不是单一开合标量。 |
| 图像和语言 | `observation/image` → `base_0_rgb`，`observation/wrist_image` → `left_wrist_0_rgb`，两者 mask=true；`right_wrist_0_rgb` 置零、mask=false。图像经 224×224 调整；prompt 由 PaliGemma tokenizer 转 token。`discrete_state_input=False` 表示 State 不加入离散文本 token；是否存在其他有效条件化路径须另看模型源码，不能从该标志推断。 |
| 归一化 | LIBERO 统计键为 `state` 八维、`actions` 七维；`PI05` 使用 quantile。状态第 i 维：`2*(x-q01)/(q99-q01+1e-6)-1`，然后补零到32维。动作模型原生 `[10,32]`；反归一化针对前七维 `(z+1)/2*(q99-q01+1e-6)+q01`，其余填充通道保留；`LiberoOutputs` 截取 `[10,7]`。官方 `Policy.infer` 同时传入 state 与 actions 供严格输出变换。 |
| 动作物理含义 | LIBERO 使用 robosuite Panda `OSC_POSE`。前 3 维是无量纲的末端平移**增量控制量**，控制器通常将 `[-1,1]` 缩放至每步 `±0.05 m`；后 3 维是轴角旋转增量控制量，缩放至每步 `±0.5 rad`，在当前末端姿态左侧合成；第 7 维是夹爪开/闭命令符号（负开、正闭），不是夹爪绝对位置。缩放与目标坐标的解释取自 [robosuite v1.4.1 OSC_POSE](https://github.com/ARISE-Initiative/robosuite/blob/v1.4.1/robosuite/controllers/config/osc_pose.json)、[OSC 实现](https://github.com/ARISE-Initiative/robosuite/blob/v1.4.1/robosuite/controllers/osc.py)及[PandaGripper 实现](https://github.com/ARISE-Initiative/robosuite/blob/v1.4.1/robosuite/models/grippers/panda_gripper.py)，属于下游仿真控制器语义，**并非输出七维本身的米/弧度单位**。 |
| 时间 | 模型 horizon=10。官方示例的 LIBERO 环境 20 Hz，默认每预测5步重规划；但数据转换脚本的 LeRobot 数据集元数据写 `fps=10`。训练样本实际时间间隔与评估控制周期的关系尚未核实，R2 不应直接假定一个 JetRover 控制周期。 |

官方完整策略调用是 `create_trained_policy(get_config("pi05_libero"), checkpoint_dir)`：由 checkpoint `params` 恢复权重，从同一 checkpoint `assets/physical-intelligence/libero` 读取统计，按顺序做 Dataset Input → Normalize → Model Transform → 模型 → Unnormalize → Dataset Output。本轮没有 checkpoint，**未调用这个加载路径**。现有 Base `Pi05PolicyAdapter` 依旧是单图/六维零状态/50×32 诊断服务，不被 LIBERO 探针替换。

## 已运行的离线检查

使用 `deployment/cloud/pi05_libero_contract_probe.py`、固定环境及官方统计，在 AutoDL CPU 执行 `SOFTWARE_PASS`。探针核对 OpenPI revision/导入路径/统计 SHA256，实际运行官方 `LiberoInputs`、`Normalize`、Resize/Tokenizer/Padding、`Unnormalize` 与 `LiberoOutputs`。合成八维状态取每路 q01/q99 中点，归一化后前八维最大绝对值 `2.61e-5`、余下24维为零；相机 masks 为 true/true/false；模拟归一化 10×32 action 经官方反归一化及截取为有限 10×7。首行探针值为 `[-0.32625,-0.24425,-0.15641,0.01221,0.03501,0.14286,0.49970]`。这些是**合成模型输出的处理器测试值**，不是模型预测或 JetRover 指令。错误统计哈希与错误 OpenPI revision 会被探针拒绝。

复现（只加载处理器，不加载权重）：

```bash
cd /root/autodl-tmp/idc-vla/Cable_robot
JAX_PLATFORMS=cpu /root/autodl-tmp/idc-vla/venvs/pi05/bin/python \
  deployment/cloud/pi05_libero_contract_probe.py \
  --openpi-checkout /root/autodl-tmp/idc-vla/third_party/openpi-RLT \
  --assets-root /root/autodl-tmp/idc-vla/runs/r15_assets \
  --data-home /root/autodl-tmp/idc-vla/cache/openpi
```

统计文件应置于 `$ASSETS_ROOT/physical-intelligence/libero/norm_stats.json`；上述目录为本次临时离线研究副本，不是完整 checkpoint。

## 未完成及 R2 边界

- `NOT_RUN`：LIBERO 权重加载、真实 `[10,7]` 模型推理、固定随机种子的状态扰动敏感性、实际动作分布及 checkpoint 与统计资产的同源核验。前提为取得约 11.58 GiB 官方 checkpoint 和可用 GPU；现阶段不把模拟数值充当 GPU PASS。
- `UNKNOWN`：训练数据中图像视角与 D405 安装位置是否可对应，实际训练动作时间间隔、Panda ee site 与 JetRover `link4`/TCP 的精确转换，以及官方 LIBERO checkpoint 的实际权重摘要。
- R2 建议输入接口：明确时间戳的 `T_base_TCP`、相机图像槽及标定变换、夹爪开合量和语言；先定义如何把 JetRover FK/反馈转为源模型八维状态，并标记两路源相机需求。输出接口：带源帧、增量/单位、控制周期、归一化资产 ID 的 `[H,7]` 候选，再交给离线任务空间重定向和工作空间/碰撞约束检查。保持研究输出与真实 Pulse 控制接口隔离。

判定：官方**源码与处理器契约**已恢复并离线验证；**实际 LIBERO 策略契约端到端验证被 checkpoint/GPU 前提阻塞**。不将 Base 换名或把 D405 单图伪装成双实图。
