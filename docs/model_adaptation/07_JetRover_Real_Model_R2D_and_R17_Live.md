# R2-D + R1.7-Live：厂商模型与真实端云 Shadow 验收

> 2026-12-08。实验冻结提交 `c30dafb6d6c20d40b242c6b6bdcf02fb41292c61`，分支 `feat/real-operation-pipeline`。全部动作为研究输出；`execution_enabled=false`、`PHYSICAL_MOTION_NOT_RUN`。本报告记录运行时快照，PID 与端口使用前须重新核验。

## 版本交接与实际进程

起点 GitHub `7a8a44c158e80395119757cc04b59d3f313df49e`；JetRover 从干净的 `b77309b` 安全快进到起点，AutoDL 起点已相同。JetRover 完成厂商模型离线工具与测试登记，提交并推送 `320401953a4bc8605d8d2e4e2ca5792a6b200802`，AutoDL 随后快进。JetRover 再提交原始反馈 Topic 兼容与 Shadow 客户端 `199aaa8a149a22a92d0dfa104cabf58ea1893e79`，AutoDL 快进；首个实际请求发现 Shadow 结果轮询缩进错误，修复提交 `c30dafb...` 并再次推送、云端快进。**正式 35 秒实验仅使用 `c30dafb...`**。实验前 GitHub、JetRover、AutoDL HEAD 和云端 `/health.source_revision` 四者均核对为该 SHA，双端工作区干净；实验期间未更新源码。

上述首测请求本身返回完整动作，但客户端在无新响应的轮询中重复记录 `NoneType.observation` 错误 4916 次；它是明确的客户端软件故障，不计入正式实验成功率。修复后首个单次请求与连续实验均已重新执行。正式运行字段及进程身份见[版本门控记录](results/r2d_20261208/version_gate.json)。

JetRover `/dev/rrc→/dev/ttyACM0`，USB `1a86:55d4` / `5A25000846`。起初 `start_app_node.service` 的原厂节点 PID 3742 独占串口，源码 SHA256 `4d37d84c...`，无持续反馈 Topic。经**本次单独授权**，确认设备及候选哈希后临时停止该服务，串口释放后仅启动隔离只读候选 `idc-r2d-readonly-feedback-3204019.service`；候选节点 PID 11365 是唯一串口持有者，节点 SHA256 `9cc19d0e...`、反馈模块 `e1daef9a...`，没有运动订阅。原厂源码、永久启动项均未修改。`d405_bringup` 通过项目 overlay 启动独立 D405 节点；相机 launch 源指向本仓库。运行 PID 和服务状态仅为当时快照，**当前开机的原厂整车 bringup 已停止**，不自动恢复以免触发 `init_pose`。

AutoDL 为 RTX 5090 / `venvs/pi05`、OpenPI 固定 `c1e40ac360185778c98cf20da2820e22d2d415e7`。独立 LIBERO 服务 PID 20975 由当前仓库 `vla_server/src` 加载，在 `127.0.0.1:8006` 回环监听；本次配置位于仓库外 `runs/r2d_r17_live_20261208/pi05_libero.yaml`，SHA256 `893cbe04e6e4acba486b63df9d4e5db389a76049fac1e7b93b65f465e15350eb`。checkpoint `/root/autodl-fs/idc-vla/models/pi05_libero`：`params/_METADATA` SHA256 `303a4e35...`，LIBERO quantile stats SHA256 `b3a44bb2...`；官方处理器的 Normalize/Unnormalize 由后端检查。JetRover 使用已验证的 SSH Host Key、密码认证，进程 PID 13691 将本地 `127.0.0.1:18006` 转至云端 8006；`/health` 身份吻合。无公网监听、无第二 RRC 持有者。

## R2-D：真实厂商模型软件实验

使用厂商 `jetrover.xacro`、原 `workspace_analysis.robot.model` 与 PyKDL FK，`base_link→end_effector_link` 五关节 `joint1`–`joint5`，ID10 `r_joint` 单独作为夹爪。展开 URDF SHA256 `47f65164e846490d5ca99ee4e3c6d88ff0902f9b976f73ac6978b99c10248851`；原 Xacro及 include 哈希、配置哈希和逐项数值见[厂商模型指标](results/r2d_20261208/vendor_model_metrics.json)。独立 FK 集成回归 `33 passed`（2 条 xacro 警告）；R2 定向测试 `13 passed`。这是厂商模型的软件一致性，**不是物理几何或 TCP 标定**。

只读调用实际运行原厂 `Board.bus_servo_read_position()` 服务，六路 `[504,765,9,222,498,505]` Pulse 返回完整；六次顺序请求跨 `50.84 ms`，无逐路设备采样时刻或原始帧，不能用于严格 20 ms 多路同步证明。经原厂配置名义 `240°/1000 Pulse` 反向映射得到 q0 `[-0.01676,-1.11003,2.05670,1.16448,0.00838] rad`；joint3 仅余约 `0.0333 rad` URDF 裕度。其角度**未独立物理标定**。

实际厂商模型上的零增量、已知 FK 可达目标、warm-start、5 mm 平移及小幅旋转通过当前研究软件判据；强姿态目标残差 `70.3 mm / 0.433 rad`、远距离位置目标残差 `713.9 mm / 0.494 rad` 被拒绝，超关节限位也拒绝。R1.7 的单腕复制与离线双图两组十步动作，在该 q0 与**未测量的源初始位姿、单位坐标映射、EE=TCP** 假设下，`source_faithful` 和 `tool_local` 均第 0 步失败；第一步位置残差分别约 `20.9 mm` 与 `14.7 mm`，不能解释为 JetRover 任务能力定论。完整原始离线 JSON 留在小车仓库外 `data/experiments/r2d_20261208/`；仓库仅保存指标摘要。Workspace/碰撞检查为 `NOT_CHECKED`。

## R1.7-Live：真实观测、GPU 推理与本地 Shadow

旧 Stage 1 客户端从 `feedback/status` 内取 `report`；当前候选将完整报告发至 `/idc_vla/real/raw_feedback`。最小客户端修改同时兼容两种来源，对原始报告作完整性、序号、接收年龄和转换检查；Shadow 模式取最接近原始报告的真实腕部 RGB 帧，强制**主机接收时差 ≤20 ms**，但不声称设备采样同步。未使用目标缓存或历史图像；只上传一张 `wrist_rgb`，服务器仅在模型输入构建时复制到两个官方槽。D405 `848×480 rgb8`、`wrist_color_optical_frame`；外部环境相机未安装，真实双相机同步 `NOT_RUN`。

正式连续运行 `35.54 s`，**41/41** 有效 `ResearchObservation` 收到对应 Request ID 的完整有限 `[10,7]`，41 次相机模式均为 `duplicated_single_wrist`，GPU 官方策略真实推理；`/v1/infer` 单独验证 `422 DIAGNOSTIC_ONLY`。相机客户端接收约 `22.0 Hz`，反馈状态约 `9.11 Hz`；合格观测的主机接收配对时差均值/P95/最大 `6.23/15.06/19.48 ms`。另有 15 次**观测候选拒绝**：原始事务过期7、序号复用4、接收时差超限4；它们未送云端。首次 GPU 编译请求 RTT/模型推理 `22.11/21.79 s`；连续阶段 RTT 均值/P50/P95/最大 `0.319/0.317/0.372/0.449 s`，模型推理 `0.113/0.106/0.136/0.188 s`，吞吐约 `1.15 req/s`；GPU 实测占用约 `8852 MiB`。原始图像、完整观测、动作和 Shadow JSON 保存在小车仓库外 `data/experiments/r17_live_20261208/`；仓库保存[连续实验指标](results/r2d_20261208/r17_live_metrics.json)。云端回归 `113 passed`，小车本地客户端回归 `12 passed`。

41 次本地 R2-A/R2-B/R2-C 均读取对应**真实原始反馈**转换出的名义 q0，并使用同一厂商 URDF/PyKDL。两种研究模式各有 `6/41` 完整十步候选；`32/41` 首步拒绝、2 次第5步、1 次第7步拒绝，主要为位置残差超当前 5 mm 研究判据。十步候选仅为 `hypothetical_perfect_tracking` 的**离线数学结果**，未通过真实 TCP/源目标坐标标定、连续路径碰撞、速度/时序或物理动作验收，绝非可执行轨迹。云端模型仍喂入**八维诊断零 State**；JetRover 真实 State 已上传并用于小车本地 Shadow q0，但不参与本版 LIBERO 模型数值条件化。

## 验收状态与后续边界

| 能力 | 状态 |
| --- | --- |
| 厂商模型 FK/IK、关节限位与离线动作展开 | `REAL_VENDOR_MODEL_SOFTWARE_PASS`，物理精度未证实 |
| 六路真实反馈、D405 单腕图像、SSH/HTTP LIBERO GPU 推理 | `LIVE_FEEDBACK_PASS`、`LIVE_CAMERA_PASS`、`LIVE_CLOUD_INFERENCE_PASS`，均有上述限制 |
| 本地真实观测驱动的 R2 Shadow 候选 | `LIVE_SHADOW_RETARGET_PASS_WITH_LIMITATIONS`；不是运动验收 |
| 外部相机、真实双机同步、物理关节/TCP/源目标帧标定、连续碰撞安全、机械臂动作 | `NOT_RUN`；`PHYSICAL_MOTION_NOT_RUN` |

下一轮若拟实机执行，必须先确认现场与独立授权，部署具运动能力且唯一占用 RRC 的厂商候选完整 bringup，核验 `init_pose` 启动风险、原厂控制入口及反馈共存；还需测定 RJ45 TCP、源/目标坐标、任务动作时间与物理关节方向/零点，并完成路径及安全检查。本轮不接入执行器，不进入 R3/R4。
