# JetRover × π₀.₅ 实时端云诊断实验（2026-11-30）

## 结论与边界

**PASS_WITH_LIMITATIONS：**当前 JetRover 的实时 D405 RGB、六路研究反馈诊断和语言指令进入 `ResearchObservation`，经 SSH 隧道与 `/v1/inspect` 到 AutoDL 的 π₀.₅ Base GPU 服务；JetRover 收到并记录完整、有限的原生 `50×32` Action Chunk。共 97/97 个已上传请求成功。动作没有进入执行器，运动权限一直为 false。π₀.₅ 后端仍使用**六维诊断零状态**，真实六维反馈只在研究观测与协议中传输；这不证明真实状态已参与有效模型决策，也不证明物理动作映射、闭环控制或 RJ45 拔出能力。

用户明确说明更换小车发生在既有反馈驱动开发之前。本次核验确认该驱动的冻结部署包已存在且 35 个文件哈希全部匹配。起初厂商 `ros_robot_controller` 独占 `/dev/rrc`，研究反馈 Topic 未发布；这只是运行模式状态，不代表驱动缺失。取得现场用户授权后，按 Stage 1 的单一拥有者流程设置本次开机 `/run` 中的 `Restart=no`，核对设备身份、进程父子关系及唯一打开者，只向当时已确认的厂商子进程发送 SIGTERM。确认端口释放后，以 `Restart=no` 启动已部署冻结包。未重编反馈驱动、未启动第二串口所有者、未发送运动或扭矩命令。实际进程 PID 是瞬态信息，复现时必须重新核对。

## 运行身份

| 部分 | 本次实际值 |
|---|---|
| JetRover 仓库起点 | `b17634503512907cc203374ca6e75de1193ddd62`，原分支；本轮客户端修改在此基础上完成 |
| D405 | `8086:0b5b`，SN `262622274500`，FW `5.15.1.55`，RGB `rgb8` 848×480，`wrist_color_optical_frame` |
| RRC | `/dev/rrc→/dev/ttyACM0`，`1a86:55d4`，SN `5A25000846` |
| 反馈冻结部署 | `real_operation_deployments/r1_f1_73aafa9ecac071206f17afb095eb938e5a56a670/run_feedback.py`；35/35 文件哈希匹配 |
| ROS2 | Humble；项目四包使用 `/home/ubuntu/zsy_projects/runtime/ros2_overlay/install` |
| 云端运行进程源码 | 服务加载时 `67ef5d19d1bd78d3577238f06d9271b174e45bb5`；仓库随后快进，不重新加载运行中模型 |
| JetRover 实验客户端 | 前两组 `stage1_inspection.py` SHA256 `623c4a610b6760dad5f460647c00deec91d7cf70a30d5fb7525d0efa6520bdbb`；补充实验增添明确新鲜度拒绝原因后 SHA256 `56c086927bb62b224479f6025d17793bfdd942fd90b3f5249adbfeede5e1fa9d` |
| 模型 | π₀.₅ Base；OpenPI `c1e40ac360185778c98cf20da2820e22d2d415e7`；JAX 0.5.3，LeRobot `0cf864870cf29f4738d3ade893e6fd13fbd7cdb5` |
| GPU | RTX 4090 D，48 GiB；服务运行时 `nvidia-smi` 显示约 **8581 MiB** 已用（快照，非本次峰值） |
| HTTP | 云端 `127.0.0.1:8005`，JetRover 隧道 `127.0.0.1:18005`；`/health` ready、GPU/model ready |

现场只读反馈短测 8 秒：状态 73/73 有效、原始六路 150/150 完整，状态发布约 9.90 Hz，原始反馈约 20.21 Hz；`motion_permission=false`、无 gate fault。示例原始 Pulse `[500,764,9,217,500,499]` 转换为名义 rad `[0,-1.10584,2.05670,1.18543,0,0.84195]`，`physical_calibrated=false`。该数值不等于独立物理角度标定，也不证明设备内部采样时刻或回复关联。

## 实时结果

`single` 是 3 秒短跑，实际得到 **2** 个请求，其中第一个满足单次实时推理检查；`continuous` 是 45 秒主实验；`continuous_diagnostic` 是针对构建拒绝原因的 30 秒补充实验。主实验与补充实验保留原始记录，均没有回放输入。

| 指标 | 3 秒短跑 | 45 秒主实验 | 30 秒补充实验 |
|---|---:|---:|---:|
| 有效 Observation / 推理成功 | 2 / 2 | **63 / 63** | **32 / 32** |
| Observation 构建拒绝 | 0 | 20 | 10（均为 RGB 接收年龄 >0.5 s） |
| HTTP 请求成功率 | 100% | **100%** | **100%** |
| RTT mean / P50 / P95 / max，秒 | .513 / .356 / .671 / .671 | **.290 / .267 / .418 / 1.004** | .510 / .263 / .646 / **6.975** |
| π₀.₅ Adapter 推理 mean / P50 / P95 / max，秒 | .133 / .123 / .144 / .144 | **.131 / .129 / .151 / .152** | .133 / .131 / .153 / .156 |
| 实际完成吞吐，Hz | .598 | **1.393** | 1.056 |
| RGB / Depth 订阅接收，Hz | 25.39 / 19.35 | **26.78 / 21.01** | 26.90 / 21.27 |
| 反馈轮询 / 状态发布，Hz | 20.02 / 10.41 | **20.00 / 9.73** | 20.00 / 9.72 |

三组共 97 个响应均为 `50×32`、1600 个有限数值，`native_action_space=pi05_base_diagnostic_native_v1`，完整 horizon，非 synthetic；响应 ID 与已上传观测 ID 匹配。主实验 20 次拒绝在旧诊断中仅归类为 `STALE_INSPECTION_INPUT`，未区分图像或反馈；随后不放宽 0.5 秒门槛，仅增加明确的拒绝原因，补充实验 10 次均为 `STALE_RGB_RECEIVE_AGE`。这些拒绝未发 HTTP 请求，不能计作推理失败。

当前运行服务上再次使用有效规范 Observation 调用正式 `/v1/infer`，结果为 **HTTP 422 `DIAGNOSTIC_ONLY`**。云端固定资产清单从实例工作根目录重新验证，**30/30 SHA256 OK**；服务日志记录 `/v1/inspect` 200 且无异常栈。

补充实验有一次 RTT 6.975 秒，但该次 Adapter 推理 0.123 秒；现有日志不能将差额全部归因于网络。第一轮 JAX 编译**不是本次实时实验测得**：此前独立、保存 D405 图像的 GPU 探针记录首次推理约 37.80 秒、其后约 0.113 秒，见 [云端部署证据](../../../../deployment/cloud/PI05.md)。本次服务在实验开始前已加载并执行过真实推理，表中是已编译后的在线延迟。旧 SmolVLA Stage 1 的硬件 GPU、模型、输入、版本与本次不同，指标仅供粗略参考，不构成严格对照。

## 复现步骤

1. JetRover 上核验设备和唯一串口打开者，按[Stage 1 维护流程](../../STAGE1_USER_GUIDE.md)取得现场授权后启动**现有**只读研究反馈包。若已经运行且 status 有效，直接复用；绝不同时启动厂商驱动。检查 `feedback.valid=true`、`gate.error=null`、`motion_permission=false`。
2. 如 D405 节点未运行，加载 `/opt/ros/humble/setup.bash`、厂商及项目 overlay，执行 `ros2 launch d405_bringup d405.launch.py`。相机节点只启动一次。
3. 云端在新终端中加载代理环境（仅在访问外网时需要），检查现有 8005 服务与 GPU；若服务未运行，用以下命令启动，不重复加载已运行模型：

```bash
cd /root/autodl-tmp/idc-vla/Cable_robot
export PYTHONPATH="$PWD/vla_server/src:$PWD/vla_protocol/src:$PWD/cable_robot_vla:$PWD"
export OMP_NUM_THREADS=4 XLA_PYTHON_CLIENT_PREALLOCATE=false
/root/autodl-tmp/idc-vla/venvs/pi05/bin/python -m vla_server.app \
  --config /root/autodl-tmp/idc-vla/runs/pi05_server.yaml
curl --noproxy '*' http://127.0.0.1:8005/health
```

4. JetRover 验证云端 SSH 主机密钥和端口空闲后建立唯一隧道；该 SSH 会交互式认证，不把口令写入命令或脚本：

```bash
ssh -fN -o StrictHostKeyChecking=yes -o ExitOnForwardFailure=yes \
  -p 29876 -L 127.0.0.1:18005:127.0.0.1:8005 root@connect.bjb1.seetacloud.com
curl --noproxy '*' http://127.0.0.1:18005/health
```

5. 在 JetRover 项目目录加载 ROS2、项目 overlay，并设置 `PYTHONPATH="$PWD:$PWD/cable_robot_vla:$PWD/cable_robot_control:$PWD/vla_protocol/src:$PWD/vla_server/src:${PYTHONPATH:-}"`，运行：

```bash
python3 -B deployment/local/stage1_inspection.py \
  --output /home/ubuntu/zsy_projects/real_operation_evidence/pi05_new_run \
  --seconds 45 --server-url http://127.0.0.1:18005 \
  --model-id pi05_base_research_inspection_v1 --request-timeout-s 120 \
  --expected-policy-type pi05_base \
  --expected-native-space pi05_base_diagnostic_native_v1 \
  --expected-shape 50 32 \
  --instruction 'Inspect the RJ45 cable and network port.'
```

分析：`python3 deployment/local/analyze_pi05_inspection.py <短跑run目录> <连续run目录> --output <摘要JSON路径>`。旧 `analyze_stage1_inspection.py` 固定 `50×6`、RTX 4080 和 CUDA 字段，不能直接分析 π₀.₅。

## 证据与后续

原始观察 JSON、PNG、反馈 report、完整动作响应和指标位于仓库外 `/home/ubuntu/zsy_projects/real_operation_evidence/pi05_live_20261130/`。本目录仅收录[指标摘要](metrics_summary.json)和[8份关键原始文件的哈希索引](evidence_manifest.json)，不提交大量图像或完整日志。云端服务日志在 `/root/autodl-tmp/idc-vla/runs/pi05_http_server_committed.log`；云端权重与软件资产见 [PI05.md](../../../../deployment/cloud/PI05.md)。

实验结束时研究反馈仍有效、运动权限 false；恢复厂商驱动可能触发初始化动作，本轮不自动恢复。π₀.₅ 权重、Tokenizer、OpenPI 源码、锁文件与启动配置的关机保存检查见 [云端部署说明](../../../../deployment/cloud/PI05.md)。用户自行关闭 GPU 实例；关机不等于释放实例。后续转入本地手眼标定、视觉辅助拔出专家程序与示教数据采集。
