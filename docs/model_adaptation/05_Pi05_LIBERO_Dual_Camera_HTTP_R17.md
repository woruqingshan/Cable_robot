# R1.7 — 可选双相机协议与 π₀.₅-LIBERO HTTP 研究推理

> 2026-12-08。范围：云端离线研究推理和 ROS2 采集代码。JetRover 未登录、未采集新图、未运行机械臂或底盘；本报告的第二路测试图像为合成图，不是已安装的环境相机。

## 边界与实现

- `ResearchObservation.images` 允许 `real_rgb`（历史单图）、`wrist_rgb`、`wrist_rgb + environment_rgb`。重复、未知、缺腕部角色均拒绝。历史 `real_rgb` 只在 LIBERO Camera Adapter 显式启用 `legacy_real_rgb_as_wrist` 时映射为腕部图；原 Base 后端仍只接受旧单图。原 `Observation` 最多四图、PNG 哈希/尺寸/编码校验、每图 1 MiB 和整个 JSON 6 MB 上限保持不变。
- ROS2 `RealObservationNode` 保留 `camera_topic` / `camera_id`；新参数 `wrist_camera_topic`、`wrist_camera_id`、`environment_camera_topic`（默认空）、`environment_camera_id`、`max_camera_skew_s`（默认 0.05）、`camera_time_semantics_verified`（默认 false）、`environment_sync_policy`。环境图像最多缓存8帧，按腕部 source stamp 最近邻配对；旧帧、重复/倒退帧、时钟域不符、超龄或超过独立 50 ms 窗口时记录原因并默认省略。腕部与真实关节反馈原有 0.5 s 新鲜度和 20 ms source skew 门槛未放宽。未配置环境相机时不等待第二路；双路配置要求明确 `wrist_camera_id=wrist_rgb`。这段 ROS2 代码仅经离线 Mock 消息测试，未在当前小车构建或实机运行。
- 云端 `LiberoCameraAdapter` 将合格外部图送入 `observation/image`、腕部图送入 `observation/wrist_image`。单腕部图在配置允许时仅在**服务器模型输入构建阶段**复制给两个模型槽，不改原始协议消息。响应 `research_metadata.camera` 记录模式、原因、源相机/图像 SHA、槽位映射、source capture stamp、receive age、skew 和阈值。双路时钟语义未核验时不声称同步；本轮合成测试的时钟参数仅服务于软件断言。
- 新增独立 `pi05_libero` Backend，使用冻结 openpi-RLT `c1e40ac360185778c98cf20da2820e22d2d415e7` 的官方 `create_trained_policy(get_config("pi05_libero"), checkpoint)`；检查 checkpoint 16 文件/总字节、统计 SHA、官方 quantile Normalize/Unnormalize 与图像 Mask。运行输入为显式的**八维诊断零 State**，不是 Panda 或 JetRover 真实状态。返回完整的反归一化 `[10,7]` LIBERO OSC_POSE 控制器动作，原值不裁剪；`semantics=unknown` 是 JetRover 侧总语义，七通道细分见 [R1.5 契约](03_Pi05_LIBERO_Official_Contract_R15.md)。`time_offsets_s` 是满足现有协议的 20 Hz **研究评估占位假设**，训练数据实际时间间隔仍 UNKNOWN，不能按此驱动机器人。`/v1/infer` 明确拒绝；`/health.supported_robot_profiles=[]`。

## 验收证据

AutoDL 2026-12-08 快照：RTX 5090、JAX CUDA 环境与 LIBERO checkpoint 可用；代码分支 `feat/real-operation-pipeline`，测试起点 Git `61346edb108d308a00d9321708ffd45294d5d9c4`。官方权重加载43.085秒；JAX设备 `cuda:0`，统计 SHA256 `b3a44bb2810436fb62917decaea58bd4d9110255df527dea21e8fd40c960bd84`，Orbax `_METADATA` SHA256 `303a4e354814928e1d29b75e310f2c1ac7e7e29b62f48395b631045ca1cffc73`。服务只在本轮探针期间监听 `127.0.0.1:8006`，探针在 `finally` 终止自己启动的进程；结束后端口连接被拒绝。未启动/停止 Base 8005 服务。运行脚本为 [`pi05_libero_http_probe.py`](../../deployment/cloud/pi05_libero_http_probe.py)，示例配置为 [`pi05_libero.research.example.yaml`](../../deployment/cloud/config/pi05_libero.research.example.yaml)。完整十步七维响应与服务日志在仓库外 `/root/autodl-tmp/idc-vla/runs/r17_pi05_libero_http.json`、`r17_pi05_libero_http.server.log`；JSON SHA256 `002f44c4dda11426dcd1d834b1cc9ec0b805d325961467195f2391e908d7e2be`。

| 验收项 | 状态与结果 |
| --- | --- |
| 协议单/双图、错误身份及 6 MB 限制 | `SOFTWARE_PASS`；旧单图 `real_rgb` 可读；新单图/双图可读，非法角色与错误图像拒绝。 |
| ROS2 可选采集与同步/降级 | `IMPLEMENTED` / `SOFTWARE_PASS`（Mock）；保留原腕部与反馈门槛，环境图可省略并记录原因。 |
| Camera Adapter 单图复制、双图绑定、Mask | `SOFTWARE_PASS`；官方策略的 `base_0_rgb=true`、`left_wrist_0_rgb=true`、`right_wrist_0_rgb=false` 已在真实 Policy 路径核验。 |
| 官方 LIBERO GPU HTTP 单图复制 | `GPU_PASS`；`/v1/inspect` 返回有限 `[10,7]`，HTTP RTT 21.689 s、Policy 21.623 s，含首次 JAX 编译。 |
| 官方 LIBERO GPU HTTP 双图测试 | `GPU_PASS`（**离线合成外部图**）；有限 `[10,7]`，HTTP RTT 0.219 s、Policy 0.122 s。此单次值不代表稳定延迟统计。 |
| `/v1/infer` | `SOFTWARE_PASS` / `GPU_PASS` 同服务核验：HTTP 422 `DIAGNOSTIC_ONLY`。 |
| 协议、服务器、ROS2 核心回归 | `SOFTWARE_PASS`：AutoDL 固定环境共145项测试通过，包含相机角色、同步/降级、HTTP Mock、Base Backend 及既有服务协议。 |
| ROS2 节点级集成测试 | `NOT_RUN`：当前 AutoDL π₀.₅ 环境没有 `rclpy`；额外尝试的3项 `test_ros_loop.py` 因导入失败未执行测试主体，3项 `test_real_node_ros.py` 跳过。临时 Mock HTTP 进程已清理。JetRover 也未连接。 |
| 真实 JetRover 腕部采集、环境相机接入、双相机时钟同步、JetRover→AutoDL 隧道、机械臂运动 | `NOT_RUN — Deferred by user; JetRover unavailable. Requires separate authorization.` |

实际 checkpoint 加载、GPU、官方变换及 `[10,7]` 有限动作由本轮 HTTP 实测；`GPU_PASS` 不表示两张**真实**相机画面已同步或可用，也不表示 RJ45 操作能力。不同 GPU、输入、编译状态的 R1.6 性能数字不能作为严格对照。

## 复现与下一轮接口

在 AutoDL 的同一固定 `venvs/pi05` 环境、仓库根目录执行：

```bash
export PYTHONPATH="$PWD/vla_server/src:$PWD/vla_protocol/src:$PWD/cable_robot_vla:$PWD"
/root/autodl-tmp/idc-vla/venvs/pi05/bin/python deployment/cloud/pi05_libero_http_probe.py \
  --config deployment/cloud/config/pi05_libero.research.example.yaml \
  --output /root/autodl-tmp/idc-vla/runs/r17_pi05_libero_http.json
```

探针拒绝占用中的 8006，并仅终止自身启动的服务。正式服务也应仅绑定回环；示例配置的 `source_revision: null` 需在冻结部署时写入**实际已提交源码** SHA，不能把探针起点 HEAD 当成运行中未提交修改的身份。R2-A 可消费：官方处理后的七通道 LIBERO 控制器动作、完整 `[10,7]` 数值、checkpoint/统计/processor 身份、相机槽位来源、诊断 State 标记和未知训练时间语义。尚需验证源动作坐标/TCP、控制周期与 JetRover 五自由度可达性；当前没有可信机器人执行映射。
