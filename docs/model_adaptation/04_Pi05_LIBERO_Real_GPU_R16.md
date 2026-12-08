# R1.6 — π₀.₅-LIBERO 真实 GPU 推理与契约验收

> 2026-12-08；全部实验为 `offline_only` / `research_inspection`。仅在 AutoDL 加载模型，未连接 JetRover、启动 HTTP 服务或产生任何执行指令。实验图像、状态和语言均为合成诊断输入，**不能评估 LIBERO 或 IDC 任务成功率**。

## 1. 服务器与 checkpoint 审计

| 项目 | 实测结果 |
| --- | --- |
| Git | `feat/real-operation-pipeline`，AutoDL checkout 从干净的 `2589d5d` 安全快进至 `82313f4`；冻结 OpenPI checkout `c1e40ac360185778c98cf20da2820e22d2d415e7`，受跟踪源码干净。 |
| GPU | NVIDIA GeForce RTX 5090，compute capability 12.0，驱动 595.71.05；`nvidia-smi` 约 32607 MiB 总显存、开始时约 32110 MiB 空闲，无其他 GPU 计算进程。 |
| Python/JAX | `venvs/pi05` Python 3.11.14；JAX/JAXLIB、`jax-cuda12-plugin`、`jax-cuda12-pjrt` 均 0.5.3，Orbax 0.11.13、Flax 0.10.2、LeRobot 0.1.0。`jax.devices()` 为 `[CudaDevice(id=0)]`，GPU JIT `sin(arange(1e6)).sum()` 成功，首次约 1.185 s。没有升级驱动、CUDA 或任何依赖。环境无 `pip` 模块，版本由 `importlib.metadata` 读取。 |
| 权重 | `/root/autodl-fs/idc-vla/models/pi05_libero`：`params/` Orbax 元数据及分片、`assets/physical-intelligence/libero/norm_stats.json`；16 个文件，12,439,085,481 字节，与 R1.5 官方公开对象清单的文件数和总大小一致。统计 SHA256 `b3a44bb2810436fb62917decaea58bd4d9110255df527dea21e8fd40c960bd84`。`params/_METADATA` SHA256 `303a4e354814928e1d29b75e310f2c1ac7e7e29b62f48395b631045ca1cffc73`，与 Base 的 `250d0ad0...` 不同。 |

此 checkpoint 没有 `commit_success.txt`，但具备 Orbax `_METADATA`、`_sharding`、OCDBT manifest 与分片。固定源码的官方 `create_trained_policy(get_config("pi05_libero"), checkpoint)` **成功恢复必需参数并完成真实 forward**；这是本轮完整性与结构匹配的主要运行证据。没有逐个比对全部 12.4 GB 文件与官方远端的密码学摘要；因此不声称逐字节官方同一性。现有 `pi05_base` 未移动、覆盖或加载到本轮策略。

## 2. 官方策略与真实 GPU 结果

可复现脚本为 [`deployment/cloud/pi05_libero_gpu_probe.py`](../../deployment/cloud/pi05_libero_gpu_probe.py)。它先核对目录、大小、统计 SHA256、OpenPI revision 与 GPU；再调用官方 `create_trained_policy()`，检查实际变换链：`LiberoInputs → Normalize(quantile) → ResizeImages → TokenizePrompt → PadStatesAndActions → 模型 → Unnormalize(quantile) → LiberoOutputs`。实际 input transforms 另含两个 `InjectDefaultPrompt`；官方输出为 `[10,7]`，全部有限。本轮代码不改现有 Base Backend。

```bash
cd /root/autodl-tmp/idc-vla/Cable_robot
OMP_NUM_THREADS=4 XLA_PYTHON_CLIENT_PREALLOCATE=false \
  /root/autodl-tmp/idc-vla/venvs/pi05/bin/python \
  deployment/cloud/pi05_libero_gpu_probe.py \
  --checkpoint /root/autodl-fs/idc-vla/models/pi05_libero \
  --openpi-checkout /root/autodl-tmp/idc-vla/third_party/openpi-RLT \
  --data-home /root/autodl-tmp/idc-vla/cache/openpi \
  --output /root/autodl-tmp/idc-vla/runs/r16_pi05_libero_probe_v2.json
```

两次独立进程的官方加载分别为 **48.65 s**、**37.76 s**；首次模型推理分别为 **52.22 s**、**20.96 s**，包括 CUDA/XLA 编译及 cuDNN 算法选择，不能当作稳定延迟。第二次进程中后续五次调用为 0.060–0.073 s，官方模型计时约 45–47 ms；第一次进程另有一次腕部图变化调用 0.365 s、内部模型计时约45 ms，差额原因未定位。一次首次编译产生 cuDNN `slow_operation_alarm`，随后正常完成，无 CUDA 错误或 OOM。第二次进程的 `nvidia-smi` 采样从 528 MiB 到加载后 8736 MiB、调用后约 8812 MiB；JAX allocator 报 `peak_bytes_in_use=7,139,168,256` 字节（约 7.14 GB 十进制）。`nvidia-smi` 为离散采样，不冒充全程峰值。

第二次进程的实际模型 baseline 第一步七维动作：

```text
[-0.4886876, 0.3896447, -0.3200985, -0.0014729, -0.0271098, 0.0695313, 0.9916310]
```

10 步各通道范围：平移 `[-0.5276,-0.3220]`、`[0.3896,0.6917]`、`[-0.3204,-0.2822]`；旋转 `[-0.00281,0.00193]`、`[-0.04939,-0.00433]`、`[0.04848,0.06953]`；夹爪 `[0.99163,1.00055]`。夹爪略超 `1`，这是实际反归一化输出，**没有在本研究探针中裁剪**。原始 `10×7` baseline、均值及完整指标见[小型结果文件](results/r16_20261208/model_probe_summary.json)；完整六组结果保存在 AutoDL 仓库外 `runs/r16_pi05_libero_probe_v2.json`，SHA256 `fe468465f913e90f95e93fc5bb566271ef6f0d3ded6e3949b9050918bf00f1a1`。

## 3. State 条件化更正与受控敏感性

**Input Contract：**官方 `LiberoInputs` 要求八维 `observation/state`，`Normalize` 确实对其作 LIBERO quantile 变换并填充到 32 维。本实验改变原始 State 第 1 通道 `+0.05`，处理后的 State 最大差值 **0.2035165**；所以 State 并非在输入处理器中被丢弃。

**Effective Model Conditioning：**固定 `pi05_libero` 配置 `discrete_state_input=False`。`TokenizePrompt` 由此向 tokenizer 传 `state=None`；两次处理后的语言 token 完全相同。`Pi0.embed_prefix()` 只构造图像/语言 token；`Pi0.embed_suffix()` 的连续 `state_proj` 分支仅在 `not self.pi05` 时运行。`sample_actions()` 读取 State 的 batch shape，但没有读取其数值用于预测。固定同一张外部图、同一张腕部图、同一语言和显式的 `[10,32]` 噪声张量（NumPy seed 7、SHA256 `06c0175d4cd02ff4749f9d56db38cf6c1b0d6a841dbd29f8db3e54a93194ca04`），同进程 baseline 重复结果的最大差值为 **0**；只改 State 后也为 **0**。这与源码一致：此固定配置的动作预测对 State 数值没有有效条件化。R1.5 将“未离散化”推断为“仍走连续 State 输入”的说法已[更正](03_Pi05_LIBERO_Official_Contract_R15.md)。跨进程两次 baseline 存在小幅数值差异，不把跨进程结果用作固定噪声敏感性结论。

**Downstream Controller State：**LIBERO 的 `OSC_POSE` 在 `env.step(action)` 时使用仿真器的**当前**末端位置和旋转，将动作解释为相对目标；这一状态依赖发生在控制器，不等于模型看到了 Observation State。JetRover 后续也必须由真实反馈与 FK 提供当前状态，不能把输出直接当绝对位姿。

同样固定输入与噪声，只改语言时动作最大差值 **1.9871**；只反色外部图时 **0.03395**；只反色腕部图时 **0.04584**。官方处理后的相机 Mask 为 `base_0_rgb=true`、`left_wrist_0_rgb=true`、`right_wrist_0_rgb=false`。这些实测只证明这两个槽位及语言能影响**合成输入下**的模型输出，不能证明真实场景语义能力，更不能把 JetRover 单台 D405 伪称两路真实 LIBERO 视角。

## 4. Action Contract 与 R2 接口建议

官方输出七维是 robosuite Panda `OSC_POSE` 的**无量纲控制器命令**：前三维是末端平移增量输入（配置尺度至每步 `±0.05 m`），接着三维是轴角旋转增量输入（至每步 `±0.5 rad`，控制器左乘到当前旋转），末维是夹爪开/闭符号命令。`[10,7]` 是预测 horizon；官方评估示例 20 Hz、每 5 步重规划，而 LeRobot 数据转换元数据 `fps=10`。训练动作时间间隔仍需溯源，不能将 10 步直接换算成 JetRover 的固定秒数。参考 R1.5 的[源码契约](03_Pi05_LIBERO_Official_Contract_R15.md)。

R2 离线接口建议分层保存，不进行 Pulse 映射或 ROS2 发送：

| 对象 | 必需字段与约束 |
| --- | --- |
| `SourceActionChunk` | `policy_id=pi05_libero`、OpenPI revision、LIBERO checkpoint metadata SHA、统计 SHA、`[H,7]` 实际反归一化动作、源相机与语言来源、采样噪声身份、源 frame、平移/旋转增量尺度、控制周期来源及未知标记。保留七维原值。 |
| `JetRoverMeasuredState` | 六路真实 Pulse、各路接收时间/有效性、名义关节转换及标定状态、FK 的 `T_base_TCP`、夹爪状态；过期/无效反馈不能替代当前状态。 |
| `RetargetCandidate` | 源控制量经明确尺度与坐标变换得到的任务空间参考增量、五自由度 IK 候选、可达性、位置/姿态残差、工作空间/全臂碰撞/任务约束结果、夹爪独立映射、拒绝原因和原始动作索引。 |

R2 可开始**离线接口与可行性研究**，但本模型在当前配置不使用 State 数值，双视角与 JetRover D405 不等价；是否继续用它作冻结权重主模型，需要在真实视觉样本和离线轨迹对照中判断。实际执行、五自由度 IK/碰撞适配及 IDC 成功率均未在 R1.6 验证。

## 5. 验收与边界

| 条件 | 结果 |
| --- | --- |
| A 官方 LIBERO checkpoint 与对应统计 | `PASS_WITH_LIMITATIONS`：独立目录、官方统计 SHA、完整文件数/大小、官方 Orbax 恢复及必需参数匹配通过；未逐文件核对官方远端密码学摘要。 |
| B RTX 5090 实际 GPU forward、有限 `[10,7]` | `PASS`。JAX CUDA JIT、官方策略推理均在 `cuda:0` 执行。 |
| C State、图像、语言敏感性 | `PASS`，限于合成诊断输入及同进程固定噪声；模型 State 数值不生效的结论由源码与实测共同支持。 |
| D 性能和 Action Contract | `PASS_WITH_LIMITATIONS`：GPU 时间/显存、数值、Panda OSC 语义已记录；训练动作时间间隔和跨本体视角语义仍 `UNKNOWN`。 |
| E R2 数据接口 | `IMPLEMENTED`（文档设计）；真实重定向算法 `NOT_RUN`。 |

未运行公开 LIBERO 真实观测推理、JetRover 输入映射、模型训练、HTTP 服务、机器人运动或 R2 算法。下一步宜在不接小车的条件下，用少量合法公开 LIBERO 观测核对视觉和动作分布，再决定当前无 State 条件化的 checkpoint 是否适合跨本体主线；同时可独立启动 R2 离线数据接口与约束可行性设计。
