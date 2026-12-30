# JetRover VLA 独立实验手册

**V15.3** 请先读[现行起点复核、预热及验收说明](VLA_PROTECTION_AUDIT.md#v153-起点复核与独立预热)。严格 H3 实验由 --cycles 指定正式轮数，另有一次不发令的预热。无屏设备每次显式传 --chassis-profile no-screen。下文标明旧版本的规则仅解释历史实验。

适用于本项目已部署的车端、Mac 和 AutoDL。真实执行只在车端终端显式启动。云端、监控和历史回放都不能开始运动。软件停止没有制动距离保证。保持现场可直接断电，全程观察整臂、腕部相机和线缆。

## V14.2 工作空间与启动前准备

[语义测试与工作空间操作说明](VLA_SEMANTICS.md)。V14.1 起支持 H=1–10，默认 3。每步从实测反馈重新求解。每组共用 15 秒观测期限，完成决策次数不代表运动次数。

V13 改了配置结构。旧版个人文件请先备份，使用 init 新建再逐项迁移。启动前在车端用 `~/jet vla config` 核对。项目默认 exploration，正式启动须先将现场确认的绝对边界（三行，每行最小、最大，基座 mm）填入 workspace.site_mm，并填写 workspace.chassis_margin_mm。项目模板两项留空，不能将以前的现场确认沿用到新环境。车端个人配置仍保存上批数值，重新检查周围空间、全臂和线缆再决定是否使用。V13 的末态已接近后壳保护范围，勿从该状态直接重复启动。

- exploration 以本次第一个 FK 为中心，仅计算一次，三轴 half_extent_mm 分别不超过 300。运行区域取初始框与现场框交集。effective_config.yaml 保存中心、请求区域和生效区域。state.workspace_half_extent_m 保持 [0.1,0.1,0.1]。两者单位和用途不同。
- precision 用 workspace.precision 历史框。rj45_task 要明确填入 workspace.rj45_task。二者均为独立模式，不能用切换模式解除探索停机。三者均不恢复 I7 的关节窗口。探索模式附加主臂链与已建模车壳、雷达包围盒筛查。它不覆盖所有附件或环境。
- 复现单步须显式设置 `--execution-horizon 1`。未批准时只能使用 preview。会话结束或父进程消失时采集退出，取消原 600 s 总时限。暂停、网络和驱动超时仍然生效。
- [V13 结果、实际边界与 GPU 对照](model_adaptation/results/e6/live_v13/README.md)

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
~/jet vla run --cycles 12 --execution-horizon 1
```

以上为复现 H1 的例子，个人配置优先于项目 YAML，显式参数优先于个人配置。每轮使用最新两张图与真实六路反馈，服务器返回 10×7，车端只转换、审核和执行第一步。动作结束后重新观测。非目标方向不会单独触发停止。边界、驱动异常或人工停止会提前结束。没有自动回位和重试。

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
- observation、logging 和 hardware 中的真实双图、真实反馈、完整记录和 1208 是当前模式契约。设置为关闭会明确拒绝。prediction_horizon 固定 10，execution_horizon 可选 1 到 10。网络端点和 SSH 方式按现有链路固定，服务端接收超时读取云端 YAML。看板改端口还需同步修改端口转发。
- V13 默认 fixed_reference 指向 V12 保存的参考；session_initial 使用每次运行第一份观测。执行 `~/jet vla pin --run-id 运行ID` 把该次 reference.json 写入个人配置并切至 fixed_reference，跨服务重启复用。pin 会更新个人 YAML，保留其他配置值，修改前可备份。切回 session_initial 只需修改 state.reference_mode。task_reference 需把同结构的 reference_pose（4×4，米）、reference_frame（base_link）、reference_source 和 reference_timestamp（Unix 秒）填入 state.task_reference。未测量请留空。任务参考是基座下的参考末端位姿。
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
- 采集超时，检查 `~/jet status`、双图和 capture.log。V13 采集进程跟随实验会话；单次取帧超时仍是 20 秒。不要把手动上传的图像当作实时输入。
- outside reviewed workspace 表示逐 Pulse 路径或反馈超出配置；outside reviewed joints、URDF limit 表示关节边界。审查现场和几何，不自动扩大范围。长按或重启 run 不会自动回到 B。
- stale observation 表示帧已过期。检查网络及预热。BUSY 或外部控制冲突时先排查其他控制程序。STOP 后查实际反馈，不根据目标值推断已停。
- 仅有旧版 ~/jet 时检查 `readlink -f ~/jet`。本车 VLA 入口在独立运行副本，非 VLA 命令委托 ~/jet.before-v12。云端 ~/vla 指向正式项目的 deployment/cloud/vla。不要替换历史工作树。

详见[限制清单与本轮实测](model_adaptation/results/e6/live_v12/README.md)。

## 仅用归档数据重新评估

在 AutoDL 使用独立评估进程，不需要小车或 ROS。把运行目录的 effective_config.yaml、reference.json 和每个有效决策目录 obsNN 中的 wire.json、fk.json、reply.json 保持目录结构放在私有路径。先确认 GPU 有空余显存，不与真机实验争用。参数为运行目录、一个不存在的新结果文件和 suite。示例使用本次已部署目录。

```bash
cd ~/autodl-tmp/idc-vla/runs/V13
~/vla evaluate run-20261229-162158-773d43c298 results-new.jsonl --suite all
```

suite 可选 language、state、vision、all。该入口重新加载 checkpoint 一次，独立推理并保存不可执行的结果。它与车端 replay 区分开，不能将结果传给 run。Mac 项目环境可用 `python -m deployment.local.e6.inspect_run 运行目录 统计输出目录` 生成本地 timeline.html 和 metrics.json。网页含原始图像，须保存在私有目录。首轮正式 V13 的图像、结果和命令见报告。

## V15 记录与独立转场

[阶段总结](model_adaptation/results/e6/live_v15/README.md)列出真实执行口径。geometry_policy 为 observe_only 时锁定后的推理不计运动。核对每个 obsNN/stepNN/motion.jsonl 的 sent、result.json 及下一观测。stale_start 表示发令起点过期，须查明耗时，不能补发。

现场单独批准 B 转场且核对全臂路径后，才可在监督终端调用 `~/jet vla recover-b --site-mm XMIN XMAX YMIN YMAX ZMIN ZMAX`，将占位符替换成本次确认的绝对毫米边界。这会真实移动机械臂，夹爪保持，单独建目录，使用 POSE GOTO B、路径复核和新鲜起点，不自动启动模型实验。STOP 或 `~/jet vla stop` 请求停止，现场须能立即断电。转场查 recovered.json 和 motion.jsonl。上次现场范围不会写回个人 YAML。

## V15.1 严格 H3 连续性验收

限定一次有人监督、非接触的 B 起点实验。三端核对同一提交及实际加载路径，运行 `~/jet status`，就绪时复用 1208 和双相机。重启后重查运行实例、云端模型、隧道和现场。单独确认任何可能调姿的启动、驱动切换和 B 转场。现场能立即停止供电。先用 config 核对个人 YAML 和命令行覆盖。下面的范围来自 V15 原现场，场地、障碍物或批准范围变化时须重新核对。个人配置中的 chassis_margin_mm 应为 5，仓库默认 null 不可直接执行。不得从 V15 旧运行目录恢复运动。

```bash
opts=(--strict-h3 --execution-horizon 3 --adapter E --state true --seed 7
      --site-mm -60 180 -80 80 180 450
      --prompt 'Move the gripper towards the yellow Ethernet cable connector.')
~/jet vla config "${opts[@]}" --cycles 30
# 仅在现场已确认本批动作范围、当前 B 构型及停止方式后，在监督终端执行一次
~/jet vla run "${opts[@]}" --cycles 30
```

保留 fixed_reference、E/E 原尺度、hold。每轮新双图和实测反馈，10×7 只取前三行，分别重解。停止用终端 STOP 或独立终端 `~/jet vla stop`。停止后核查实际静止，不自动回 B、不补跑。几何锁定后不得自行恢复。撤销本次模式只需在后续独立实验省略 --strict-h3，不写回个人 YAML，不改驱动、镜像或启动项。

| 环节 | V15 参数与处理 |
|---|---|
| 观测和云端 | 采集超时 20 s，HTTP 超时 130 s，响应身份和有限值检查。每步发令前检查同组观测年龄 15 s，含前面子步耗时 |
| 反馈 | 1208 唯一发布路径、序号、状态和原始数据检查。三组反馈各轴极差 ≤5 Pulse，与上个实测点差 ≤3 Pulse。发令起点 300 ms，反馈间隔 500 ms |
| 动作 | 原请求和量化后限 100 mm、5°，IK 及舍入后残差 ≤5 mm、0.10 rad。设备和 URDF 限位、非零运动、至少 2 s、22 Pulse/s、最长 30 s |
| 空间 | 初始 FK ±300 mm 与现场框取交集，完整名义插值路径及反馈检查，底盘净距下界须大于 5 mm。State 半宽 0.1 m 另计 |
| 运动中 | 回显、转发、反向、超调、路径偏离、反馈时效、判稳、人工停止等继续由原控制器处理。判停后不得补发 |

严格模式将 candidate_policy 和 geometry_policy 设为 stop。慢规划时主线程继续读取同一反馈流，独立线程只计算和写计划。约 100 ms 开始轮询，结果返回时若反馈已用掉至少一半起点时效，继续取新反馈。五轴起点变化时仅在原漂移限制内允许一次发令前重算，第二次仍变化则停。详见 plan.json 的 planning_ms、replans、review_folder、anchor_sequence 和 anchor_age_ms。原始时间戳不改。实际发令仍检查 300 ms。

仅当当前状态已通过，原候选因 link2 对 back_shell_black_link 的名义路径审核失败，才在首条指令发出前对该子步尝试另一解。将求解器副本的 J2 出向边界收至本次 Pulse 增量的一半，向起点取整，沿用同一目标和所有量化、速度、路径、几何审核，要求位移与请求点积为正。失败则停。成功时 primary_*.json 保留原解，ik.json 和 clearance.json 为采用解。重算时查 replan 子目录。该方法可能增加跟踪残差，不保证后续还有解。

验收检查独立 run 的 summary.json、各子步 result.json 与 motion.jsonl。要求 strict_h3_pass 为 true 且 total、decisions、done、full_chunk 均为 30，sent 和 completed_steps 均为 90，无部分、拒绝或只读轮。预览永不计通过。异常退出时另查 cycle、substep、reason、stale_start、service_fault、hardware_fault 与实际回读，异常中的未结算轮次不通过。bounded_j2_steps 单列。原始图像与轨迹私有保存。

### 如何区分起点变化和底盘间隙拒绝

先查 summary.json 的 reason、cycle、substep、full_chunk、partial_chunk、sent 和 completed_steps。done 包含已处理但未完整执行的轮次。对照 obsNN/stepNN 下的 motion.jsonl 和 result.json 确认发令和完成情况。

- `planning anchor changed twice` 出自 strict_h3.prepare。3 Pulse 是规划期间相对上次反馈和本次规划起点的变化上限。即使变化未超限，返回计划时前五轴仍须与用于审核的起点逐项相同。首次不一致会用新反馈重算一次，再次不一致即停。对比 input.json 和 replan/input.json 可定位第一次变化。失败分支未保存第二次变化后的最终反馈，不能据此推断具体轴或机械漂移。
- `chassis envelope` 或 `current chassis` 才提示检查候选路径或当前姿态的底盘间隙。分别查 clearance.json、start_clearance.json 和 replan 子目录。若有备选解，还需区分 primary_* 与最终解。Chassis.review 检查上臂等连杆与后壳及雷达的名义分离下界，不能用夹爪距底盘的目测高度替代。5 mm 是 V13 引入的工程余量，非传感器读数。严格 H3 仍要求下界大于 5 mm。
- 此次排查只补充说明，保留发令前、运动反馈和回 B 的几何审核。核实模型误差时应对照同一关节姿态、同一对部件的最近表面，区分已到达位置与未执行候选。
