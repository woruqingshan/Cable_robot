# Phase 1.8-B · 真实双相机与官方 GPU 联调

2026-12-24，基线 b166a82。小车为唯一提交端，AutoDL 从相同 HEAD 运行私有实验副本。车端 ~/jet status 初始 factory，经现场确认 ~/jet start 恢复 1208、原厂 ServoManager 和两路相机，真实反馈 10/10。无 ROS 动作发布，无底盘、夹爪或机械臂运动实验。棋盘和外壳跟踪未验收。

## 模型与回放

RTX 4080，驱动 580.105.08，CUDA 12 插件、JAX 0.5.3，实际 cuda:0。冻结 OpenPI-RLT c1e40ac360185778c98cf20da2820e22d2d415e7，LeRobot 0cf864870cf29f4738d3ade893e6fd13fbd7cdb5。Pi05LiberoPolicyAdapter.start 检查 16 文件、12439085481 字节、元数据、统计 SHA 与单次 Normalize/Unnormalize，调用 create_trained_policy。权重未重新下载。策略加载 45.07 s，首次调用含编译 46.06 s，预热后同一输入约 122 ms。首次服务尚未监听时一次连接失败，未计入模型推理。

H18_EbhM2R/replay12 请求 SHA 与 metadata 一致、两路解码与 input.npz 逐像素相同。私有 SSH 传输保持原时间戳，外层 X-Mode=replay，服务器逐字节核对。固定 seed 7 的 [10,32] 噪声，直接两次和 HTTP [10,7] 有限值，最大差 0，HTTP RTT 4.514 s。[回放输出](results/phase18bc/replay.json)。本次沿用 ResearchObservation、codec、官方后端和 PolicyActionChunk，通过专用回环 /v1/inspect 采集内部计时，未启动生产 FastAPI 路由或 /v1/infer。专用服务仅供诊断，不能作为控制服务。

## 输入与输出

DaBai 640×360 → observation/image → base_0_rgb，D405 848×480 → observation/wrist_image → left_wrist_0_rgb。独立 RGB8 HWC PNG，按角色绑定，缺图拒绝。右腕补零，mask 为 true/true/false。全分辨率经冻结 JAX linear resize + 黑边至 224 方形，无裁剪、镜像或翻转。轻量组先由车端 PIL bilinear 等比补边至 224，不主张与 JAX 原图组逐像素相同。模型 Observation.from_dict 把 uint8 映射到 [−1,1]。私有对照图用冻结变换在 CPU 重建回放及首个实时原图，非 GPU 内存截屏。[形状和张量摘要](results/phase18bc/audit.json)。

语言按原文经 PaliGemma 分词，最大长度 200。真实 Pulse、关节 rad、夹爪、名义 FK 在分析记录独立保存。正式输入为诊断零八维，经检查点分位数归一化、填充至 32。S1 仅见 C 阶段。record.raw 为去噪输出 [10,32]，官方反归一化后保留七通道，单位 controller_input。时间步 0.05 s 是评测假设。严禁解释为直接关节或米制命令。

## 复现

按[环境恢复](../DEVELOPMENT_ENVIRONMENT.md#2026-12-24--phase-18-b-服务器恢复)准备服务，私有 SSH 仅监听回环。车端使用 jet 的 ROS 与 Python 路径，RUN 为新私有目录。原图端口 19853，轻量转发本地 19855 至同一云端 19853。

```bash
python3 -m deployment.local.phase18_live "$RUN" "$H/replay12/request.json"
PI05_COMPACT=1 PI05_LOCAL_PORT=19855 python3 -m deployment.local.phase18_live "$RUN" \
 --output "$RUN/live" --seconds 440 --camera-id wrist_rgb \
 --environment-camera-topic /environment/rgb/image_raw --camera-pairing-basis host_receive_diagnostic \
 --camera-identities "$IDENTITIES" --model-id pi05_libero --feedback-pairing-policy bounded_wait \
 --instruction 'Lift the gripper above the table.'
```

拒绝单图，单请求在途，达到 20 个有效响应或超时退出。主机接收配对上限双图 50 ms、腕图反馈 20 ms，未验证曝光同步。序号为观测序号，相机源以各自 header 时间戳去重，ROS2 图像无独立硬件帧号。服务端 pre/post 是官方 infer 内部计时，server 另含协议、绑定和后端复核。GPU 计时含阻塞同步。车端 e2e 从配对就绪到解析 JSON，含构建、存盘和传输，不跨机相减。原图第二轮中断时 ROS 二次 shutdown 导致采集汇总缺失，保留逐帧日志，已修复重复关闭。另为不完整 HTTP 请求加入大小和读取时限，未重新加载 GPU 测此保护。

## 结果与限制

[各轮分母与时延](results/phase18bc/transport.json) · [轻量实时逐条及 IK](results/phase18bc/live.json) · [原图排队](results/phase18bc/first/live.json) · [原图限流](results/phase18bc/full/live.json)

|批次|保存观测|双图|收到有效响应|失败或未返回|
|---|---:|---:|---:|---|
|原图排队|25|19|3|2 HTTP 400 缺图，2 超时，积压中止 18 条无响应记录，另 1 次配对拒绝|
|原图单请求|8|7|5|缺图 1，超时 2，采集阶段拒绝数未知|
|224 实时单请求|26|21|20|缺图 5，超时 1，另 3 次图像状态时差过大、2 次无新帧|

全部保存 59 条收到 28 份有效响应。以车端实际收到且校验成功为准。轻量组双图 20/21，保存观测 20/26，含采集拒绝 20/31。两路各 20 个不同哈希且源时间戳无重复。轻量组请求中位 116847 字节，转换与再编码中位 175 ms。首轮原图请求积压，未返回项不得算成功，未与限流组合并估计延迟。

|轻量组 ms|P50|P95|最大|
|---|---:|---:|---:|
|初次协议编码|6.69|12.00|14.29|
|官方推理前处理|16.33|25.55|26.41|
|同步 GPU|103.67|104.35|104.61|
|后处理|2.32|3.97|4.95|
|服务器合计|137.18|146.88|147.13|
|HTTP RTT|4166.74|16298.76|50476.18|
|端到端|4591.71|16693.55|50910.39|

当前双段隧道和传输路径不满足快速闭环。排队、网络和压缩须分开复测。未分解单向网络时延。原图和轻量组内容、采样时刻与链路负载不同，不能把时延差全部归因于缩放。
