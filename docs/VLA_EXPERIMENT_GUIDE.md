# JetRover VLA 独立实验手册

适用于本项目已部署的车端、Mac 和 AutoDL。真实执行只在车端终端显式启动。云端、监控和历史回放都不能开始运动。软件停止没有制动距离保证。保持现场可直接断电，全程观察整臂、腕部相机和线缆。

## 快速开始

先把 CLOUD、PORT、ROBOT 换成实际的服务器地址、SSH 端口和小车地址。登录时由 SSH 提示输入密码。首次连接核对主机指纹。下面三处终端保持打开。

**AutoDL 终端**（Mac 上先运行 `ssh -p PORT root@CLOUD`）

```bash
~/vla serve
~/vla status
```

启动后等待 status 返回包含 cuda、protocol 12 和 states 的 JSON。启动过程中会显示日志。已运行时 serve 复用进程。查看服务默认配置用 `~/vla config`。首个请求涉及编译，实测约 49 秒，先做预览，以免运动观测超时。

**Mac 项目根目录**（含 deployment 的 Cable_robot 目录）

```bash
./deployment/vla-connect root@CLOUD PORT ubuntu@ROBOT
```

这一条命令建立到云端的本地转发、转回车端的反向转发、看板端口和车端看板。终端保留，浏览器打开 [实时看板](http://127.0.0.1:18768/)。SSH 需允许 TCP 转发。端口 19854 与 18768 仅监听回环。已建立的同端口隧道不能再开一份。

**车端终端**（Mac 另开终端运行 `ssh -t ubuntu@ROBOT`）

```bash
~/jet status
# 仅未就绪且已确认整条启动路径净空时使用下一行
~/jet start
~/jet vla status
~/jet vla preview
```

READY 时跳过 start。默认 start 会移动到 B，`~/jet start --pose none` 才是不调姿启动。VLA 终端不会自动初始化。status 的 8765 应有双相机字段，19854 应显示模型版本和设备。看板两路实况并非推理帧，精确对应以请求 ID 为准。起点腕部看不到目标也能推理。

核对下面的限制、首步方向、现场余量以及当前配置。**下面命令会产生真实运动。** 已就绪且已预热时，只需执行这一条。

```bash
~/jet vla run --cycles 12
```

run 默认 12 轮。每轮使用最新两张图与真实六路反馈，服务器返回 10×7，车端只转换、审核和执行第一步。动作结束后重新观测。非目标方向不会单独触发停止。边界、驱动异常或人工停止会提前结束。没有自动回位和重试。

## 配置与覆盖

`~/jet vla config` 打印实际文件路径与生效 YAML。默认是 [deployment/config/vla_experiment.yaml](../deployment/config/vla_experiment.yaml)。首次建立个人副本运行以下命令，已存在时 init 拒绝覆盖。

```bash
~/jet vla init
nano ~/.config/jet/vla.yaml
~/jet vla config
~/jet vla preview --cycles 2 --state false --seed 19 --prompt "Reach the yellow cable."
~/jet vla preview --adapter E --state true
~/jet vla preview --state-adapter D --action-adapter E
```

可用 `--config 文件路径` 显式选择完整文件。优先级为不可覆盖的设备及控制保护，其次是指定文件或个人文件或项目默认文件，最后应用合法 CLI 覆盖。--adapter 同时选两个适配器，单独的 --state-adapter、--action-adapter 优先。同样参数可用于 run，例如 `~/jet vla run --cycles 20 --state true --adapter E --seed 19 --prompt "Reach the yellow cable."`，请先确认新条件。preview 默认一次，只采集推理并给出 IK 和区域结果，不能代替实际发令前的全部检查。

- model 只支持 pi05_libero。True 和 False 共享权重，按请求选择已加载的分词变换，核对实际 Token、开关、噪声、模型版本、摘要与输入 ID。False 仍传输真实状态，提示词不包含离散 State。
- state 和 action 独立选 A–E，含义见[坐标与夹爪](model_adaptation/V12_FRAMES.md)。E 为本次基线。更改 workspace_half_extent_m 会改变 E 动作尺度。不要通过改符号追逐画面中的目标。
- observation、logging 和 hardware 中的真实双图、真实反馈、完整记录和 1208 是当前模式契约。设置为关闭会明确拒绝。prediction_horizon 固定 10，execution_horizon 固定 1。网络端点和 SSH 方式按现有链路固定，服务端接收超时读取云端 YAML。看板改端口还需同步修改端口转发。
- session_initial 使用每次运行第一份观测。执行 `~/jet vla pin --run-id 运行ID` 把该次 reference.json 写入个人配置并切至 fixed_reference，跨服务重启复用。pin 会更新个人 YAML，保留其他配置值，修改前可备份。切回 session_initial 只需修改 state.reference_mode。task_reference 需把同结构的 reference_pose（4×4，米）、reference_frame（base_link）、reference_source 和 reference_timestamp（Unix 秒）填入 state.task_reference。未测量请留空。任务参考是基座下的参考末端位姿。
- 现场未实测时保持 gripper.calibrated 为 false，action.gripper_mode 为 hold。不得用原厂演示端点代替实测。

## 暂停、停止和退出

另开一个小车 SSH 终端，按需要分别调用 `~/jet vla pause`、`~/jet vla resume`、`~/jet vla stop`。看板提供同样入口。暂停等待当前动作完成，恢复后复采，暂停超过 120 秒结束。STOP 在运动循环检查时请求停止，网络等待时要等请求返回或超时才退出。终端输入 STOP 或 Q 加回车也可以中止。已结束的批次不能恢复。看板断开不代表已停止，优先确保人员和设备安全。

实验结束确认无运动后，Mac 连接窗口 Ctrl-C 结束看板与隧道，AutoDL 用 `~/vla stop` 停模型。该命令不会关闭计费实例，需要时在 AutoDL 控制台关闭。车端继续保留 1208 和相机，按小车既有停机流程支撑机械臂后正常关机。不要在运动中关闭驱动。

## 查询、导出与复现

```bash
~/jet vla list
~/jet vla report
~/jet vla replay --run-id 运行ID
~/jet vla export --run-id 运行ID
```

省略 ID 时指向最近一次，包含预览。车端 `~/.local/share/jet/vla/run-*/` 下有 effective_config.yaml、metadata.json、limits.json、reference.json、summary.json、report.html。obsNN 中 request 是原始双图与反馈，wire 是发送的紧凑双图，fk、reply、steps、ik、plan、motion.jsonl、result、timing 记录各阶段。末轮只采集的帧可没有 reply，拒绝的步可没有 plan。result.next_id 链接后一个观测。云端保存 10×32、Token 和 mask 于 `~/autodl-tmp/idc-vla/runs/platform/时间目录/inference.jsonl`。

replay 只读取已记录模型输出，不重新推理或发令。export 输出含私有双图的压缩包。Mac 运行 `scp ubuntu@ROBOT:~/.local/share/jet/vla/运行ID.tar.gz .`，用 `tar xzf 运行ID.tar.gz` 解压，浏览器打开 report.html。复现实验需同时保存云端记录、代码版本、配置、参考和新旧观测差异。旧输出不得进入硬件。切勿将私有文件提交 GitHub。

## 常见问题

- 19854 拒绝连接或空响应，检查云端 status、转发终端及端口占用。模型冷启动需等 READY。查看 `tail ~/autodl-tmp/idc-vla/runs/platform/log`。服务旧版本需先停再启动。
- 采集超时，检查 `~/jet status`、双图和 capture.log。采集进程沿用 600 秒上限，长批次可能提前结束。不要把手动上传的图像当作实时输入。
- outside reviewed workspace 表示逐 Pulse 路径或反馈超出配置；outside reviewed joints、URDF limit 表示关节边界。审查现场和几何，不自动扩大范围。长按或重启 run 不会自动回到 B。
- stale observation 表示帧已过期。检查网络及预热。BUSY 或外部控制冲突时先排查其他控制程序。STOP 后查实际反馈，不根据目标值推断已停。
- 仅有旧版 ~/jet 时检查 `readlink -f ~/jet`。本车 VLA 入口在独立运行副本，非 VLA 命令委托 ~/jet.before-v12。云端 ~/vla 指向正式项目的 deployment/cloud/vla。不要替换历史工作树。

详见[限制清单与本轮实测](model_adaptation/results/e6/live_v12/README.md)。
