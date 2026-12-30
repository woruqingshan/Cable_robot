# DEVELOPMENT_STATUS — 当前开发状态与文档索引

## Current Snapshot

2026-12-30 · [V15.3 严格 H3](VLA_PROTECTION_AUDIT.md#v153-起点复核与独立预热) · SOFTWARE_PASS，真机与 GPU NOT_RUN。已在 fbea59b 上更新车端。独立只读预热、同一步内按实测起点选已审计划、逐帧审计、按 --cycles 验收。下一次由操作员启动到 B，确认无屏配置后做一批 30 轮。

2026-12-30 · [V15.2 可选无屏机箱](VLA_PROTECTION_AUDIT.md#v152-可选无屏机箱) · 车端 ebd70ee 无屏配置已验证，两条历史原路径通过。正式 1 次推理、1 步完成、0 个完整 H3。第 1 轮第 2 步起点两次变化，严格验收未通过。

[V15.1 真机保护机制核对表](VLA_PROTECTION_AUDIT.md) · 按触发阶段区分起点、几何、控制权和运动反馈。仅文档，运行逻辑未变。

2026-12-30 · [V15.1 停发判读](VLA_EXPERIMENT_GUIDE.md#如何区分起点变化和底盘间隙拒绝) · 区分起点重算、几何拒绝与完成计数。仅文档更新，控制逻辑未变。

2026-12-30 · [V15.1 严格 H3](model_adaptation/results/e6/live_v15/V15_1.md) · SOFTWARE_PASS，真机 NOT_RUN。新增可选的 --strict-h3、慢规划反馈刷新、同目标 J2 备选解及严格完成统计。下一步 B 起点单批 30 轮 90 步。

2026-12-30 · [V15 阶段总结](model_adaptation/results/e6/live_v15/README.md) · 共 38 次正式推理，21 个模型子动作，6 个完整 H3。主批与 B1 均因后壳几何下界锁定。用户暂停后续测试。

2026-12-30 · V15 首轮 017b4bc，3 次正式推理、2 个完整 H3、6 次发令。第三轮 IK 和底盘检查超出 300 ms 起点时效，未发令。去重几何顶点并按父盒下界筛选，保留原时效。单独记录显式 B 转场，未自动恢复。
2026-12-29 · [V14.2 离线复核与语义实验计划](VLA_SEMANTICS.md) · SOFTWARE_PASS，真机与真实 GPU NOT_RUN。加斜向几何下界、工作空间裁剪明细、整立方体只读预览、按场景保存和冻结 State 的配对评估。V13 第二轮名义路径原下界 3.242 mm，5 mm 判据下复核下界 5.255 mm。未更改真实现场边界、默认 E、硬件保护及几何停发策略。

2026-12-29 · V14.1 车端按子步实测反馈重解 IK、独立记录反馈和底盘下界；几何停发后保留只读观测。

2026-12-29 · V14.1 配置与云端支持 1–10 步，设定 H3、100 mm、固定 V12 参考与 hold。下位控制未改，待车端集成。

2026-12-29 · [V13 报告](model_adaptation/results/e6/live_v13/README.md) · 2 次正式决策，1 次完整物理闭环。第二步 10.438 mm 超限，事后后壳下界 3.242 mm。另有 141 次真实 GPU 对照。私有双图和网页留在 Mac。

2026-12-29 · V13 追加 GPU 实验入口只读取已采集双图与保存的固定参考。与控制进程隔离，不写可执行动作。

2026-12-29 · V13 支持三种工作区与独立固定 State 参考。采集跟随会话，保留失败尝试和逐轮关联。探索发令须配置现场范围与底盘余量。

2026-12-29 · [V12 用户手册](VLA_EXPERIMENT_GUIDE.md) · [条件、时延及结果](model_adaptation/results/e6/live_v12/README.md)。12 次 GPU 请求含 6 次预览，真机 5 轮，第 6 步越界未发。手眼复用，环境外参及夹爪端点待测。

2026-12-29 · V12 完成 5 轮真机闭环，第六步 XYZ 越界前停批。增加参考冻结、轮间暂停复采和报告逐组反馈。

2026-12-29 · V12 预览 True→False→True 全部真实返回，新增 Mac 隧道入口、跨实验双图看板和棋盘候选解。用户选 hold，棋盘几何待补。

2026-12-29 · V12 车端统一入口、独立目录、采集与推理计时、自动首步和只读回放。部署后进行真实预览。

2026-12-29 · V12 首阶段集中配置、A–E 映射、持久参考、双分词路径与常驻服务。夹爪未实测，默认占位与 hold。

2026-12-29 · [V11 端云闭环](model_adaptation/results/e6/live_v11/README.md) · 6 次真实推理含 2 次预览，2 次真实发令及完整闭环。首批第 3 步、12 轮批次第 1 步在 J2/J3 越界前停止。反馈 FK 净位移 14.31 mm，未验证靠近目标。

2026-12-29 · 按用户澄清，12 轮改为车端自动首步执行闭环，取消未运行的纯观测入口。每步自动审核，越界整批结束。

2026-12-29 · V11 真实闭环两轮完成，第 3 轮 J2/J3 越过已批准范围，停批。允许独立连续观测模式在不发令时继续推理并保存越界 IK。

2026-12-29 · V11 常驻真实预览第二帧 GPU 154 ms，端云往返 3.34 s。新增最多五轮单步、观测关联、实时监控和暂停停止，尚未发令。

2026-12-29 · V11 首次 live True E GPU 预览已返回，未发令。复用 R1.7 紧凑双图并保留原图，加入连续采集及受监督执行回调。

2026-12-29 · V11 单次候选入口上传新观测，校验双图和姿态摘要，保留十步预测，只审查首步。

2026-12-29 · V11 常驻推理入口复用 E6 True，首个现场 FK 固定工作区参考，按请求摘要绑定结果。

2026-12-29 · 常规项目启动默认 B；[端云流程与标定进度](model_adaptation/23_Phase18E6_State_Conditioning.md#v10-实机进度与下一阶段) 记录先环境后腕部的观察方式。暂缓 State 后训练。

2026-12-29 · V10 [动作审核](model_adaptation/results/e6/live_v10/README.md) 三种子 G3 与 False 首步均向后，未执行。E 缩放增加几何前缀，任务增益未知。

2026-12-29 · V10 [真实 GPU 推理](model_adaptation/results/e6/live_v10/README.md) 36 次已取回校验。False 配对差为 0，True 解码 L2 均值 0.1599，未证实任务改善。

2026-12-29 · V10 已按现场确认执行一次 B，末组 503/653/231/232/498/489。普通 jet start 默认 B，保留显式 --pose none。新采观测进入正式配对实验。

2026-12-29 · V10 真实双图已采集，E6 新增单次 ResearchObservation 和配对推理入口。未发令。

2026-12-28 · V9 工位建议与[标定路线](real_operation/PHASE17_WORKSPACE_DESIGN.md#v9-现场试摆与技术路线)已更新。先按 J1 前 225 mm、J2 上 220 mm 试摆。当前末端轴线与视野不适合接触，未执行标定和插拔。

2026-12-28 · V9 [真机批次与误差分析](real_operation/PHASE16I7_V9.md) 计划 60，尝试 10，发布 7，正常 5，正式 3。A 漂移、B/C 判稳后保护、D 越界、E 视觉不足。原始 3521 文件校验一致。暂停扩大运动，保持不补偿，转入非接触测量准备。

2026-12-28 · V9 C01m 预审错误引用 B01m，未发令。按实际事件顺序使用最近运动的独立反馈终点，缺失时拒绝发令。

2026-12-28 · V9 A 两对后起点漂移暂停，B01p 判稳后 J3 单点偏移保护。修复 State 标签引号解析，--only 限定明确剩余编号。

2026-12-28 · V9 首次只读观察时双图回调与反馈同队列出现超时，改为独立进程，未发布运动。

2026-12-28 · V9 实现 I7 五组有限批次，复用 ROS 上下文和 IK，实测前逐段重算，记录保护结果及双图。未开始正式批次。

2026-12-28 · V8.1 [I7 首批实测](real_operation/PHASE16I7_CARTESIAN_REPEATABILITY.md#v81-x-首批实测) 发布 2 段，均判稳。+X 10 mm 后 J4 偏移保护退出，Tag 9.53 mm。重新确认后独立 −X 10 mm 完成，Tag 6.93 mm。暂不扩批或拟合补偿。

2026-12-28 · V8.1 I7 发令前遇孤立空帧时检查最近一次检测，保留 300 ms 时效与全部姿态约束，记录漏检。首轮因视觉未就绪未发令。

2026-12-28 · V8.1 I7 单段相对位移改为实时反馈准入，历史静态窗口只用于原协议或独立诊断，实测待执行。[说明](real_operation/PHASE16I7_CARTESIAN_REPEATABILITY.md)。

2026-12-28 · V8.1 [工程规范](../AGENTS.md) 区分运动、测量和专项诊断。长期静态采样不得默认成为新实验前置条件。实时状态和物理保护仍须核验。

2026-12-28 · V8 现场确认显式启动 B 正常。[I7 更新](real_operation/PHASE16I7_CARTESIAN_REPEATABILITY.md) 四向运动学通过，503/503 Tag 合格。两轮共 2,402 组静态反馈均出现 J3/J4 关联跳变，I7 动态 BLOCKED，未发令。下一步先定位静态异常，再做相对 ±X。私有双图新增 40 组、四批次。

2026-12-28 · V8 [启动脚本](MANUAL_TEACH.md) 已部署。重启后 1208 已在运行，显式 ~/jet start 经独占、反馈及双图检查后执行一次五轴 B，11.016 秒返回，现场确认运动正常。原厂通电行为未改。实测 B 的 Tag 503/503 合格。

2026-12-28 · V8 Manual Teach 已在真机发出 10.25 秒多轴命令。现场确认位置无误。末段 J3 极差 6 Pulse 触发保护，未重发。已将五帧结束窗口移至指令时长后 0.3 秒，调整后的窗口尚未再次运动验证。

2026-12-28 · J1 +30 Pulse 现场观察明显转动、无异常。506→目标 536→判稳 533，未回位。[I7 准入与统计](real_operation/PHASE16I7_CARTESIAN_REPEATABILITY.md) 静态双图 10 组（单构型），Tag 合格 0/123，当前四向均未通过运动学或历史路径约束，动态 NOT_RUN。隔离定向测试 166 passed，2 条历史转义警告。工位对照暂缓。

2026-12-28 · 1208 [手动示教](MANUAL_TEACH.md) SOFTWARE_PASS，车端 21 项通过。一次 J1 SET 发令、回显、转发与反馈通过，504→判稳 507→后读 506，目标 511。精确到位未通过，未实测制动。无自动回位。

2026-12-28 · I6 原始复算 PASS_WITH_LIMITATIONS，13 段、11 完整、2 中断。车端隔离回归 142 项通过。[实测报告](real_operation/PHASE16I6_CARTESIAN_ACCURACY.md) · [逐段复核](real_operation/experiments/phase16i6_20261225/audit.json)。前两段旧源码仅有哈希，私有证据已独立保全。未发令。

2026-12-28 · V6-A [I6 转录复核](real_operation/experiments/phase16i6_20261225/fk_review.md) PASS_WITH_LIMITATIONS。13 段的 91 项名义 FK 数值与转录相容，11 完整、2 中断。原车端取证 BLOCKED（SSH 连接受限），禁止据此宣称完整归档。Mac 用 bash deployment/local/i6_save.sh 先读状态，再将分离补丁、未跟踪文件、I6 目录及摘要流式保全到私有新目录，逐项核对 inventory 和遗漏，勿公开原包。合成 Git 仓库测试通过。原工作树不做同步或清理，未启动任何驱动。

2026-12-27 · [E6 CPU 归档和复现](model_adaptation/results/e6/README.md) PASS_WITH_LIMITATIONS。C 五种输入仅四种分箱，S0 与 S3 同箱。18 项测试、156 条模拟分析通过。GPU 0 次，等待 AutoDL 实例与连接。先原版分词，再 33 次 pilot，保留 False 正式基线。未部署或启动服务，车端仍先保全 I6。

2026-12-27 · [E6-B/D](model_adaptation/24_Phase18E6_Token_Activation.md) IMPLEMENTED，18 项 CPU 测试通过，含固定源码文本路径、几何往返及既有回归。D1 三对图像可回放。缺原版词表与统计，实际 Token ID、严格加载及 E6-C/E NOT_RUN。无车端、服务或权重修改。

2026-12-27 · [E6-A](model_adaptation/23_Phase18E6_State_Conditioning.md) 研究设计完成。冻结 State 条件化优先于 V4 扩展。E6-B–G NOT_RUN，E7 预留。现场优先 I6 保全。

### 2026-12-27 · V4 离线研究（PASS_WITH_LIMITATIONS）

- [复现与索引](research/v4/README.md) · [M4](research/PHASE20_M4_VALIDATION.md) 255 种划分；双探针 30/36 有定义，平均 ρ .676，按种子分组不稳定。200 起点、1800 历史配对、4800 合成配对。真实跨工位 NOT_RUN。
- [Oracle](research/PHASE21_ORACLE_ANALYSIS.md) 66 个决策点无 H 差异；[扩展和消融](research/PHASE21_ALGORITHM_ABLATION.md) 90 个同尾策略候选池未延长 H。压力组渐进到达 24/24、末段调姿 23/24，完整后续均 22/24。下一轮优先独立受限几何和交接位姿，不增加 K 作为主线。
- [示范接口](research/JETROVER_DATA_COLLECTION_SPEC.md) SOFTWARE_PASS，13 项定向测试通过。无 GPU 训练、部署、服务变更或运动。上线先保全 I6，随后按原计划完成 I7、标定与独立实测。

2026-12-26 · [1.9-A/B](model_adaptation/22_Phase19_Replay.md) SOFTWARE_PASS（历史回放、模拟递推），C NOT_RUN。[2.0/2.1-A](research/PHASE20_PILOT.md) PASS_WITH_LIMITATIONS：D1 重算一致，50 构型 450 例，10 组配对前瞻无 H 增益。无新运动、服务启动、部署或参数修改。车端恢复仍先 I6 保全。

2026-12-26 · [E3](model_adaptation/20_Phase18E3_State_Adapter.md) SOFTWARE_PASS；[E4](model_adaptation/21_Phase18E4_State_Experiment.md) 历史响应复核通过，新增 GPU NOT_RUN。

2026-12-26 · [E1](model_adaptation/18_Phase18E1_State_Contract.md) / [E2](model_adaptation/19_Phase18E2_State_Routes.md) 静态审计完成。当前冻结配置无状态数值预测路径，保留外部真实反馈。原训练作业未核验。

### 2026-12-26 · 开发优先级与阶段映射

离车先做 [1.8-E State 契约及实验](model_adaptation/PHASE18_ROADMAP.md)，再做 [2.x 未来可操作性研究](research/PHASE2_ROADMAP.md) 和 [1.9 软件闭环](model_adaptation/PHASE19_ROADMAP.md)。历史编号保留。Notion P1 对应 1.6，P2 对应 1.7/1.8，P3 对应 1.9，P4 对应 2.x。历史 P2 工作空间代码继续复用。工程验证与论文贡献分别评价。

下表各行依次列出依赖输入、实现与输出、离线验收、现场验收、当前状态。PLANNED 为设计，IMPLEMENTED 为已有代码，SOFTWARE_PASS 为定向测试通过，LIVE_PASS 为指定现场验收通过，PASS_WITH_LIMITATIONS 为有限证据，BLOCKED 为缺少条件，NOT_RUN 为尚未运行。下列为规划时快照，后续以上方增量为准。

|阶段|输入 → 实现与输出|软件验收|现场验收|状态|
|---|---|---|---|---|
|1.6/I6 执行基础|全姿态目标、反馈和 Tag → 位移、跟踪及异常对账|逐段重算和回归|13 段中 11 完整、2 中断，原始证据待取|PASS_WITH_LIMITATIONS|
|1.6-I7 精度|I6 归档后匹配起点 → 前进 5/10/20/30 mm、后退、上下、可行左右及固定 A/B|预演与全姿态筛选|每条件至少三次有效样本，分开报告姿态、跟踪、重复性和 Tag 噪声|NOT_RUN|
|1.7-A 场景|URDF、网口几何 → 工位筛选|可达与间隙检查|固定工位实测复核|PASS_WITH_LIMITATIONS|
|1.7-B 任务位姿|多轴姿态和双图 → 环境、Tag、工具与 TCP 变换|非退化和留出误差|独立姿态和插头夹持验证|BLOCKED|

恢复连接后先只读 `~/jet status`，记录 Git 状态、HEAD、两类 diff、未跟踪及必要忽略项。仓库外私有备份 staged/unstaged 二进制补丁和额外文件，核验 SHA-256 后才 fetch。保留原树和 I6_SDiS，核查 phase1_batch、phase16i6*、测试、grid/metrics/versions.json、traces.json.gz、计划源码哈希、独立 probe、Tag、事件、固定 B 与两次中断。新目录复算，脱敏提交，禁止重跑恢复或上传原图、网页和私有日志。然后 I7、工位标定、E5、1.9-C。新增运动另需现场授权。


### 2026-12-25 · Phase 1.6-I6 笛卡尔精度实验，结果摘要已归档

- [真机结果与数据范围](real_operation/PHASE16I6_CARTESIAN_ACCURACY.md) 共 13 段，11 段完整、2 段保护中断。前进 10 mm 的 Tag 位移 10.41 mm，姿态变化 1.79°。固定 B 点 3 次到达，最大两两距离 2.23 mm。未验证物理 TCP 精度。
- 本次依据终端输出保存报告和脱敏 CSV。下次车端上线先保留未提交修改，核对并补交 I6 源码、测试与完整脱敏记录，无需重跑动作来恢复数据。

### 2026-12-25 · Phase 1.6-I5 部分完成

- [固定目标与方向对照](real_operation/PHASE16I5_REPEATABILITY.md) 12 段含准备，9 段完整，3 段判稳后保护。J3 正向 30/50 实走 22/43，同目标双向差 9 Pulse。J1 +50 在线 44，保持轴 J3 偏移触发停止，缺匹配重复。下一步保留停机前后同步证据、重新审核独立批次，不自动恢复或补偿。

### 2026-12-25 · Phase 1.6-I4 / 1.7-B / D1 构型对照

- [真实运动](real_operation/PHASE16I_APRILTAG_PHYSICAL_VALIDATION.md) 4段。J1 +30/3s 实走27。J3 新构型 +30/6s 与 +30/3s 均实走24，反向 −30/3s 走−29。Tag 端点可用，整段覆盖有限。起点波动阻止后续50 Pulse和重复定位，未补偿、未自动重试。
- [相机标定](real_operation/PHASE17B_CAMERA_CALIBRATION.md) 仅软件与数据采集诊断。没有独立验证外参和 TCP 精度。下一步先解决保持轴波动和采集缺组，再采独立多轴姿态、匹配行程对照。
- [D1 对照](model_adaptation/17_Phase18D1_Configuration_Analysis.md) 固定历史动作严格量化 FK 十步从13增至177/270，邻域研究候选188/270。无新推理，无 VLA 执行。
- [示教](MANUAL_TEACH.md) 仅真实读取及预演。

### 2026-12-24 · Phase 1.8-D1 临时 RJ45 工位

- [目标响应](model_adaptation/16_Phase18D1_RJ45_Target_Grounding.md)。补载 Orbbec 工作区后 READY。9 组有效双图，选 3 个时刻，10 种子 × 47 条件，共 1410 次冻结 GPU 推理。无下发、无物理任务验收。提示可改变动作，视觉定位证据不足。
- A 组 270 条中完整 IK 27 条，量化后可编码 13 条。下一步 D2 优先目标移动对照、外参与 TCP 标定、量化约束及其他模型比较。

### 2026-12-24 · Phase 1.8-B / C

- [路线](model_adaptation/PHASE18_ROADMAP.md) · [真实双图 GPU](model_adaptation/14_Phase18B_Real_Dual_GPU.md) · [策略响应](model_adaptation/15_Phase18C_Policy_Response.md)。回放一致，轻量实时 20/21 双图请求成功，含全部采集尝试 20/31。原图另 8 份有效响应。66 次对照显示双相机及语言敏感、State 数值无响应。28 条离线轨迹均未十步通过。无运动下发或物理验收。
- 收尾只读复查为 NOT READY，1208 反馈 10/10，环境相机话题未发布。未恢复相机或重跑推理。后续先核验观测，再改善传输、工位与工具对齐、跨构型方向评价。GPU 环境见 [恢复说明](DEVELOPMENT_ENVIRONMENT.md)。


### 2026-12-22 · Phase 1.7-A

- [水平 RJ45 工位设计](real_operation/PHASE17_WORKSPACE_DESIGN.md) 已完成离线筛选。首选网口位于 J1 正前 225 mm、J2 上方 220 mm，须实测夹持 TCP、基座高度和环境外参再重算。腕部末段可能出画，接触和碰撞未验收。
- 本轮仅 ~/jet status 及只读采集，READY，无动作下发、无新动态对照。统一恢复规则见 AGENTS.md。209 项回归通过。

### 2026-12-22 · 重启恢复入口

- 小车现场手动运行 `~/jet start`，只读检查 `~/jet status`。[操作与诊断](DEVELOPMENT_ENVIRONMENT.md#2026-12-22-手动恢复-jetrover)。本次重启后已恢复 1208 增强版、独立控制器、双相机、8765/8767，重复运行无重复单元。未执行动作。正式运动仍须重新预检。

### 2026-12-22 · Phase 1.6-H / 1.8

- [真机与 AprilTag](real_operation/PHASE16H_20261222.md)。本日 J2 6 秒 −28，J1 3 秒、2 秒均 −27 Pulse，历史 J1 6 秒也是 −27。三段运动均判稳，视觉端点均无效，无自动重试或回位。J3 快速对照暂缓，先验证标记实物。199 项测试通过。
- [CPU 输入](model_adaptation/13_Phase18_CPU_20261222.md)。15 组真实双图及反馈，2 组本机 HTTP 回放通过。真实八维语义、训练域对齐未验收。未启动 AutoDL，未推理或执行 VLA 动作。
- 当前为临时增强驱动、独立 ServoManager 和双相机。重启后重新核验。下一步验证同一外壳锚点的动态覆盖，再做匹配构型重复和 J3 对照。未部署补偿。

- **交接方式**　每轮更新本节，写明是否下发、是否观测到运动、是否取得有效对照及下一步。后续日期记录仅作证据，按最新实测更新判断。

| 阶段 | 完成后应能回答的问题 |
|---|---|
| 1.6-G 动态测量 | 单段是否有可信四项对照？据此恢复 E1–E5 六段采集 |
| 1.6-H 误差分析 | 偏差如何随方向、距离与构型变化？独立复测是否支持补偿？ |
| 1.7 实验环境与空间标定 | 固定 IDC 面板与相机后，环境相机、基座、腕部、工具和 RJ45 TCP 的变换是否经实测验证？ |
| 1.8 VLA 输入适配 | 双图、关节与夹爪状态、语言、时间同步和归一化能否组成模型有效输入？接口可并行开发，输出重定向与真实闭环另行验收 |

### Phase 1.6 实验证据（新到旧）

- 2026-12-19 · [Phase 1.6-F 反馈估计与监督](real_operation/PHASE16F_FEEDBACK_ESTIMATION_AND_SUPERVISION.md) · 8819 组历史静态回放、17 类反例和 1251 组现场旁路完成，157 项测试通过。静止名义 FK 峰值 4.59 → 1.42 mm。J3/J4 跨关节尖峰、18/600 异常密度和碰撞验证未完成，MOTION_BLOCKED。未运行实体动作。
- 2026-12-19 · [J3/J4 端电压实测](real_operation/PHASE16_DYNAMIC_20261219.md) · 只读候选完成 268 次舵机查询，原增强驱动与 ServoManager 已恢复。恢复后第二窗 20/600 超出静态基准带，运动仍未放行。145 项测试通过。
- 2026-12-19 · [J3/J4 供电与总线复核](real_operation/PHASE16_DYNAMIC_20261219.md) · 1253 组无丢组，静态偏差仍超密度上限。确认运行版本电压读取接口命名错误，隔离修复已编译，未切换。动态实验未运行。
- 2026-12-19 · [Phase 1.6-E 重启复核](real_operation/PHASE16_DYNAMIC_20261219.md) · 增强反馈和双相机恢复，新增静态 J3 双峰与 J4 视觉复核。跨窗口恢复及异常密度仍未通过，未下发动作。
- 2026-12-19 · [Phase 1.6-E](real_operation/PHASE16_DYNAMIC_20261219.md) · 六段通过独立运动学筛选。两轮共 2408 组真实反馈均出现 J3 成簇尖峰，正式预演被拒，真机 0 段。保持静止，排查后重新审核。127 项回归通过。
- 2026-12-19 · [Phase 1.6 静态视觉](real_operation/PHASE16_STATIC_VISION_20261219.md) · 150 秒 1502 组真实反馈，28 个跳变边沿中 19 个可配对，未见超过静态背景的明显外壳运动。124 项测试通过。保留运动保护，未验证动态跟踪与物理 TCP 精度。

## Phase 1.5 最近运动状态
- 2026-12-19 · [连续真机路径](real_operation/PHASE15_FEEDBACK_AND_STEP_SIZE_20261217.md) · [逐帧曲线](real_operation/experiments/phase15_20261217/chain_19/tracking.png)。增强 RRC 和原厂 ServoManager 独立运行，未回位。修复静止起点窄幅散布错误拒绝，保留原运动保护。122 项回归通过。
- 新下发 −Y、−X、+Y 三段均稳定，沿向完成率 85.18%、83.60%、79.21%。−X 终点误差 6.79 mm，现场确认续测后 +Y 相对原审核路径偏移 11.37 mm，超过 10 mm，已停止。停后 J3 最低 8 Pulse，接近本批下界。不可自动续用旧批准。
- +Z、斜向、旋转与耦合未执行。先核验 J3 跟踪和累积下偏，另审有更大关节余量的构型。自由空间及在线 VLA 验收未通过。

## 历史快照 · Phase 1.5 批量（2026-12-17）

- 2026-12-17 · Phase 1.5 · [批量报告](real_operation/PHASE15_FEEDBACK_AND_STEP_SIZE_20261217.md) · [实测曲线](real_operation/experiments/phase15_20261217/full_suite/figures/tracking.png)。合成 72 条，40 条通过路径，26 条现场审核。本轮完成 +Y 10 mm 去程，名义 FK 沿向 7.718 mm、77.18%，终点残差 2.381 mm，J1 欠 5 Pulse。历史 5 mm 未重做。真实 TCP 未测量。
- 恢复段 J1 从 530 指向 514，第二组回读 534 触发反向保护，已请求停止，未继续回位或测试。另 25 条获审去程 NOT_RUN。614 组被动复核 J1 530–531，增强控制态和 ServoManager 保持运行。疑似瞬态异常，物理原因仍未确认，先核实方向与停止后连续反馈，再重新现场审核。不可续用原批次。
- 固定参考 VLA 41 组仅 38 号通过十步机械臂路径，夹爪语义阻止重采样及实体对照。步长排名和多方向实体结论未建立。回归 113 项通过。

## 历史快照 · Phase 1.5 单段（2026-12-17）

- 2026-12-17 · Phase 1.5 · [增强控制态单段报告](real_operation/PHASE15_FEEDBACK_AND_STEP_SIZE_20261217.md) · [实测图](real_operation/experiments/phase15_20261217/pilot/tracking.png)。PASS_WITH_LIMITATIONS。静止首轮 J4 偏离 6 Pulse 拒绝，独立复核 1202 组含 9 次孤立偏离通过。运动继续检查原始反馈。98 项测试通过。
- 现场批准后仅执行一次 +Y 5 mm / 2 秒位置优先合成轨迹。J1 目标 516，验收 511，关节跟踪未通过。重规划起点名义 FK 沿 +Y 2.58 mm，方向偏差 1.92°，完成 51.64%。未独立测量 TCP。未回位。结束时临时增强 RRC 控制态和原厂 ServoManager 在运行，整车服务 inactive。重启后须重新核验。
- 下一步单独审核 10 mm，对照同主动时间下的分段效果。未验证多段可靠性、完整姿态适配或在线 VLA。

## 历史快照 · Phase 1.5 只读阶段（2026-12-17）

- 2026-12-17 · Phase 1.5 · [反馈与步长报告](real_operation/PHASE15_FEEDBACK_AND_STEP_SIZE_20261217.md) · [图表](real_operation/experiments/phase15_20261217/overview.png)。基线 c53d84f。重启后经授权恢复 10 Hz 增强只读节点，原厂整车 inactive。P0 反馈连续，J4 仍超 3 Pulse，静止准入 BLOCKED。腕部画面未见明显同步变化，不能判定真实机械抖动。未切换控制模式，零运动指令。
- 已接入增强反馈匹配和固定主动时间分段，控制模式未实测。离线 432 候选，固定全局参考的 41 组真实 VLA 中仅 38 号完整通过，J3 余量不足。先定位跳值、通过连续静态验收，之后再审核 +Y 5 mm 筛查。只读观测不能用于运动放行。

## 历史快照 · Phase 1.4（2026-12-17）

- 2026-12-17 · Phase 1.4 · [方向与耦合报告](real_operation/PHASE14_ACTION_SPACE_VALIDATION_20261217.md) · [真机记录](real_operation/experiments/phase14_20261217/runs.json) · [收尾状态](real_operation/experiments/phase14_20261217/closeout.json)。基线 f129d52a，57 项定向回归通过。
- SOFTWARE_PASS，真机 BLOCKED。初态 20 mm 仅位置 25/26，保姿 5/26。+Y 20 mm 配合绕基座 Z 轴 −10°、0°、+5°、+10° 分别通过 2、4、7、10 步，暂停后再现。A 实际 4 条均保护中断，13 条位置命令转发可核对，+Y 前五步名义有效位移 7.87 mm。C、D 实体 NOT_RUN，未验收在线控制。
- 同日后续经现场授权切换到增强只读临时单元，原厂整车 inactive，未执行 bringup 或回位。[静态对照](real_operation/experiments/phase14_20261217/feedback_comparison.json) 中原厂 568/568、增强 600/600 组有效，J4 分别有 3、4 次超过 3 Pulse 的跳变，增强原始回包也包含跳变。只读模式无运动订阅。先独立核实静止抖动，后续反馈通过后再审核 5 mm 分段，不能使用本次历史值直接执行。

## 历史快照 · Phase 1.3（2026-12-15）

- 2026-12-15 · Phase 1.3 · [诊断报告](real_operation/PHASE13_FEEDBACK_AND_TRACKING_20261215.md) · [反馈窗口](real_operation/experiments/phase13_20261215/feedback_recovery/before_60s.json) · [历史时序](real_operation/experiments/phase13_20261215/timing_analysis/timing.png)。分支 `feat/real-operation-pipeline`，基线 c26c818。定向回归 42 项通过。
- P0 BLOCKED。60 秒窗口 0/86 组有效、6 次服务超时。现场批准仅重启增强 RRC，旧进程退出后单节点启动在 DTR 返回 Errno 110。复核时整车其他节点仍在，RRC 无持有者，无当前姿态。没有重启完整 bringup。下一步需现场确认定向恢复 USB 与驱动，之后重新做 60 秒验收。
- P1–P3 未执行，未添加补偿。P4 仅复核历史日志。A / Local 段间间隔合计 0.553 / 1.046 s，多数段到期后仍在运动。先解决反馈，再做单变量 J3 与同起点 Global 验证。

## 历史快照 · Phase 1.2（2026-12-15）

- 2026-12-15 · Phase 1.2 · [报告与图表](real_operation/PHASE12_TRAJECTORY_TRACKING_20261215.md) · [实测摘要和文件身份](real_operation/experiments/phase12_20261215/A/summary.json) · [漂移对照](real_operation/experiments/phase12_20261215/global.json)。分支 `feat/real-operation-pipeline`，实测基线 ceed66f 加工作树。31 项定向测试通过。
- A 真机六点外伸 6/6，名义 FK 累计 97.32 mm，净位移 94.32 mm，耗时 11.09 s，位姿 5/6、关节 2/6。现场确认可见，有分段停顿。未回位、未提速。A 完成后真实反馈中断，未重启驱动。B 按用户要求暂缓，禁止把末次姿态当实时读数。
- C 已复核。样本 40 的全局终点偏差 39.56 mm，局部目标已偏移 36.70 mm，当步误差 3.92 mm。D 仅离线，历史种子 10/10 可求解，A 末次构型第 3 步超审核区、第 9 步 IK 超位置容差。下一步先恢复稳定反馈，再做同起点 J3 时间、方向和幅度对照，独立审批固定参考实测。

## 历史快照 · Phase 1.1（2026-12-15）

- 2026-12-15 · `feat/real-operation-pipeline` · Phase 1.1 · **PASS_WITH_LIMITATIONS**。[代码与报告](real_operation/PHASE1_LONG_TRAJECTORY_20261215.md) · [实测版本及数据摘要](real_operation/experiments/phase1_long_20261215/summary.json) · [分支提交](https://github.com/woruqingshan/Cable_robot/commits/feat/real-operation-pipeline)。实验基线 f37ad4c 加摘要中的工作树。定向回归 25 通过。
- 增强厂商驱动下 T2 往返 4/4 段、T3 原始 π₀.₅-LIBERO 样本 40 全 10/10 步真机完成。名义 FK 稳定点累计 55.70 / 89.49 mm。14 段均从实测状态重算并经离线复核。五轴关节达标 3/4、3/10，当步名义位姿达标 4/4、4/10。
- T3 前六步有稳定残差，最终相对同起点理想 R2 目标偏差 39.56 mm、0.1978 rad。优先检查 J3 跟踪、累计偏差与偶发无效读数。碰撞、物理 TCP 和真实 RJ45 均未验收。增强服务是本次开机临时状态，下次重新核验。旧预演不授予运动权限。

## 历史快照 · Phase 1 初次动作测试（2026-12-15）

- 2026-12-15 · `feat/real-operation-pipeline` · Phase 1 动作适配真机验证。已核验发布的[实验与代码 72c915ca30cae72cbf4c6c931a6fcd90053f9974](https://github.com/woruqingshan/Cable_robot/commit/72c915ca30cae72cbf4c6c931a6fcd90053f9974) · [分支最新提交](https://github.com/woruqingshan/Cable_robot/commits/feat/real-operation-pipeline)。实测基线 `5efe675ac4e571a085e1cf0c644dc2c9d13db116` 加本轮车端源码，实际加载文件 SHA256 见[摘要](real_operation/experiments/phase1_20261215/summary.json)。原厂驱动未替换。
- 已恢复历史 41 组，严格重放 6/41。六条筛选样本在本次初态下原 R2 浮点 6/6、量化 5/6，冻结参考 Horizon 2/6。完成关节映射与批次反馈门控，18 项定向测试通过。
- T2-A 实测 ID1 由 503 到 510，目标 516，超过 4 Pulse 到位阈值，超时请求停止。T2-B、T3 仅预演，实体 NOT_RUN。下一步现场复核偏差和方向，在重新确认的包络内恢复跟踪验证，再执行多点 IK 及真实 VLA 短前缀。
- [Phase 1 报告](real_operation/PHASE1_ACTION_EXECUTION_20261215.md) · [T2 反馈](real_operation/experiments/phase1_20261215/t2_results.json) · [T3 动作与预演](real_operation/experiments/phase1_20261215/t3_results.json)。以下内容保留历史时点的工作方式与结论，当前交付约定见 [AGENTS.md](../AGENTS.md)。


> 更新：2026-12-14｜仓库 `woruqingshan/Cable_robot`｜工作分支 `feat/real-operation-pipeline`。
> Task 02 开发起点 HEAD：`6488d7061b3e02a559b4cd349b8b60caf00fb9e6`；此前通用接口开发起点 `604fce1b` 与环境整理起点 `67ef5d1` 保留在历史记录。研究目标见 [PROJECT_CONTEXT.md](PROJECT_CONTEXT.md)，环境见 [DEVELOPMENT_ENVIRONMENT.md](DEVELOPMENT_ENVIRONMENT.md)。

## 当前增量：R3-D v2 开源优先 IK 与动作适配验证（2026-12-14）

起点本地及fresh-fetch GitHub均为干净70355d23337f02da3ba4751cf3c62f683c0f777f。按用户最新约定仅本地commit，push由用户执行；AutoDL/JetRover不参与本轮，不宣称它们已同步。

`SOFTWARE_PASS / REAL_VENDOR_MODEL_SOFTWARE_PASS / PHYSICAL_MOTION_NOT_RUN`：实际接入官方MoveIt KDL2.5.9插件、独立编译TRAC-IK2.2.0官方API、隔离Pink4.4.0/Pinocchio3.9.0差分IK。109项定向回归通过（旧96+新13），独立复核1500位姿，原生/PyKDL最大矩阵差2.22e-16；源码/模型/原始动作哈希保留。

小范围正前方场景：4个FK见证正控制、2个局部扰动、8个真实保存动作配置×9方法=126标准记录，另24多seed/预算诊断单列。所有方法正控制严格/任务4/4。KDL Full十步native CPU均值约0.500ms，含IPC/每步FK的adapter wall约7.49ms；R3 Horizon API CPU约334ms、Stage约2383ms。统计仅4例、调用边界不同，不是普遍速度排名或实时保证。建议未来普通Full-Pose IK优先MoveIt KDL；本轮未替换原默认链路，原R2/R3数值实现继续冻结。

几何归因：在当前轴向合成TCP及模型结构下，固定位置yaw偏转0.175rad的Alignment要求即使允许5mm位置误差，轴误差下界仍约0.15084rad>0.10，名义模型下不兼容。位置与朝向一起由FK构造的局部非零yaw则可行；不能泛称只有yaw=0能操作。真实保存VLA严格/任务仍0/8，多个Position-only方法位置8/8，q0/Source EE状态和真实坐标标定缺失，不能评价为真实RJ45或VLA理解成功。

`COLLISION_VALIDATION_DEFERRED`：保留原MoveIt/FCL诊断与未决装配重叠，不豁免新pair。工具/port仍SYNTHETIC_UNCALIBRATED；实体执行、Gazebo闭环、GPU推理未运行。两组九方法RViz实际回放及进程清理通过。TRAC原有2.0.1 overlay不改，Pink依赖冲突仅在独立venv修复；MTC Humble只审计。来源/License/API统一记录，常规IK/最小二乘/正则和stage编排不称为原创算法。

详见[R3-D报告、选型与复现](model_adaptation/12_R3D_OpenSource_Retargeting_Validation.md)、[原始数值/图像与双哈希](model_adaptation/results/r3d_20261214/manifest.json)。下一步保留VLA合同/帧适配、任务必要约束和独立验收，基础IK优先上游；标定与碰撞可信前不推进实体RJ45验收。

## 当前增量：R3-C 碰撞子集审核与阶段条件化重定向（2026-12-13）

起点本地/GitHub/AutoDL均为干净d2384d35，fresh fetch及真实持久化挂载/小型模型元数据读取成功；没有启动GPU任务。原85项测试、18任务与真实VLA重放和碰撞诊断全部原样复现，候选最大差0；旧结果目录未覆盖。

`REAL_VENDOR_MODEL_SOFTWARE_PASS / STAGE_AWARE_SYNTHETIC_TASK_PASS / PHYSICAL_MOTION_NOT_RUN`：新增独立显式五阶段约束、冻结目标的十步联合求解、配置/原生反例测试、111输入共563方法/消融记录及两组实际RViz五方法轮换回放。96项定向测试及既有MoveIt/FCL原生回归通过；独立FK复核5630位姿、222次R2重算，差0。修正初版fixed-task辅助计数口径，原run保留，主要strict/stage结论未变。

阶段判据与严格5mm/0.10rad独立：自由接近Stage3/6、Fixed0/6、Horizon3/6；75网格阶段Stage13/75、Fixed15/75、Horizon15/75，Stage未全面胜出。Stage预算29/75、Fixed36/75；原18组分别9/18、8/18。真实保存VLA全部0/8，q0仍为反事实、阶段标签合成。缓存度量在两例各3次重复中q完全相同、CPU约降44%，属于实现成本优化，不是算法优势。

`COLLISION_MODEL_REVIEWED_FIXED_SUBSET_ONLY / COLLISION_CHECK_NOT_PASSED`：316状态、163pair，仅重新绑定原5对有固定链证据的装配许可；原始/审核后均316/316自碰撞，环境29/316。活动机构/非相邻运动/环境pair未豁免；lidar原厂碰撞几何覆盖也不完整。全部厂商候选碰撞验收未通过，不能宣称整体COLLISION_MODEL_REVIEWED或COLLISION_CHECK_PASS。无障碍检测正例仅合成primitive夹具。工具/网口未标定，41组数据仍DEFERRED_DATA_UNAVAILABLE。

详见[R3-C完整报告与复现命令](model_adaptation/11_R3C_Stage_Aware_Collision_Validation.md)、[数值/图像及双哈希证据](model_adaptation/results/r3c_20261213/manifest.json)。原R2/R3-A及厂商源/权重/执行门控未改。下一步先补CAD/装配审核与TCP/网口实测、处理约束微小越界和预算失败，再研究碰撞优化；Gazebo和物理执行未启动。

## 当前增量：R3-B 本地真实模型、离线 VLA 重放与碰撞诊断（2026-12-13）

`REAL_VENDOR_MODEL_SOFTWARE_PASS / SOFTWARE_PASS / PHYSICAL_MOTION_NOT_RUN`：本地原仓库已拉取全部远端分支并切至正式 `feat/real-operation-pipeline`。B0 基线 GitHub/本地/AutoDL 同为 ac8716f6；AutoDL 从干净9c314235安全快进，SSH、真实 fuse.autofs 挂载和模型可读性已核验。历史 pi05 环境缺失，r3a-cpu 可用；未重装云端或启动 GPU。

复用厂商 Xacro、PyKDL 与原 R2/R3-A，85项定向测试通过。12个 Xacro 源哈希与R2-D一致，历史q0 FK差约1.11e-16；本机展开URDF字节SHA不同，未将其冒称47f65164。B2-A两个真实保存VLA输出×两个明确反事实q0×两坐标模式，四种方法严格整段均0/8。B2-B独立合成任务18配置：Weighted/Position/Horizon/Task严格完整3/2/6/6；均不代表真实RJ45成功。固定任务约束会限制自由接近，姿态松弛通过须另报严格位姿失败。

RViz已实际显示真实厂商模型、参考/候选路径和失败点；回放进程组清理已修复并确认无遗留。MoveIt/FCL加载简化柜/面板，检查全臂及点间0.02rad采样；原厂mesh装配重叠和夹爪面板相交仍阻塞，`COLLISION_CHECK_PASS: NOT_PASSED`。Gazebo只审计，未搭闭环；原41组数据保持`DEFERRED_DATA_UNAVAILABLE`。完整[报告与复现入口](model_adaptation/10_R3B_Real_Model_Workspace_Validation.md)、[结果](model_adaptation/results/r3b_20261213/)分别记录动作/模型/场景真实性、环境、数值与限制。R2/R3-A基线、权重、门控、厂商源码未改。

## 当前增量：双相机性能分析与可选配对优化（2026-12-11）

基线Git5e2c8e9。完成A单腕/B双相机/C双相机+固定2Hz预览各60秒，以及原实现/优化各180秒、同代码latest60秒与两次bounded_wait60秒。读取事务约2.7ms、反馈轮次约100ms，所有窗口收到的原始反馈均完整，无读取错误或队列丢弃，内核过滤无USB异常；未取得“环境相机拖慢RRC”的证据，不修改驱动或提高反馈频率。

`SOFTWARE_PASS / LIVE_PASS_WITH_LIMITATIONS`：主180秒有效观测277→329、双图270→300，双图吞吐1.50→1.67/s（+11.1%）；全部候选双图比例76.70%→84.99%，候选352→353。反馈年龄P95 122.53→98.36ms，CPU均值约49%不变。代价是双图skew P95 28.96→38.22ms、降级7→29，未稳定达到90%目标。保留显式 `--feedback-pairing-policy bounded_wait`：每个原0.5秒候选槽最多120ms处理相邻回调，逐次核验最新状态；默认仍latest。全部窗口无反馈或图像复用；20ms/50ms/0.5秒门槛和严格源时间路径不变。

另修复纯预览默认持续写图（可用record-preview-sensors恢复旧保存方式）及CameraInfo相机身份。139项测试及cable_robot_vla增量构建通过。完整分母、等待/构建耗时、事务统计、取舍和未解决项见[性能报告](real_operation/DUAL_CAMERA_PERFORMANCE.md)与[指标](real_operation/experiments/dual_camera_performance_20261211/summary.json)。本轮不连接AutoDL、不更改永久配置、R2/R3或机器人驱动，不进行物理运动。测试后恢复双相机和回环预览，RRC仍为原只读候选唯一所有者。


## 当前验收：双相机按需启动、配对和本地预览（2026-12-11）

`SOFTWARE_PASS / LIVE_PASS_WITH_LIMITATIONS`：复用厂商Orbbec1.5.11和未改动D405入口，双相机可独立启动/停止。共享记录器隔离图像、CameraInfo、设备身份及统计；R1.7源采集和研究客户端使用同一最近邻配对核心。本地HTTP/JPEG预览经Mac SSH隧道实测，显示双路画面、FPS、年龄、配对及反馈，不需要FastAPI。新增根AGENTS.md的独立文档提交为c96872c89bcb33735c3eaf3219dc5e2c077e5a6d。

连续360.14秒：708个候选中537组有效观测，526组真实双图、11组降级；条件配对526/537=97.95%，全部候选双图526/708=74.29%。配对Mean/P95/Max为12.68/33.52/49.51ms；腕图/反馈Max19.96ms。169个候选因原20ms门槛拒绝，另2个启动缺输入。腕/环境RGB接收23.16/23.80Hz；3579/3579组六路反馈完整，窗口内驱动无效计数未增加。不能解释为设备曝光同步或30FPS保证。

最终生命周期重测及旧单腕入口实测通过，软件122项、两包增量构建通过。[专项报告](real_operation/DUAL_CAMERA_20261211.md)及[摘要](real_operation/experiments/dual_camera_20261211/summary.json)记录分母、失败、源码哈希和限制；[相机Runbook](../camera/README.md)提供经核验的环境/启动/停止/预览/恢复流程。

`NOT_RUN`：用户确认AutoDL未开机，本轮未进行真实双图GPU推理或云端FastAPI/HTTP回归，不启动付费实例。`PHYSICAL_MOTION_NOT_RUN`；空间标定、模型训练、R2/R3算法改动均未进行。原厂整车服务保持停止，仅获授权的已有只读候选独占RRC；相机、预览和隧道按需运行，无永久开机修改。


## 当前增量：实机审计与双相机任务开始（2026-12-11）

`LIVE_AUDIT_PASS_WITH_LIMITATIONS`：JetRover干净源码从e3b919a快进到正式GitHub9c314235。D405和DaBai DCW均识别；复用未改动的D405 launch后，初始20秒两路RGB/Depth/CameraInfo均收到，RGB约26.79/25.86Hz，无重复/倒退stamp。初始原厂bringup占RRC、无研究反馈；用户已授权临时停止原厂服务并启动已有只读候选，后续状态以本轮验收为准。

`DOCUMENTATION_IMPLEMENTED`：新增根AGENTS.md，修正README及R2-E State条件化旧表述。[双相机专项记录](real_operation/DUAL_CAMERA_20261211.md)保存硬件、依赖、生命周期和限制。当前尚不宣称5分钟、真实双图Observation或云端验收通过。R2/R3算法不变；`PHYSICAL_MOTION_NOT_RUN`。


## 当前增量：R3-A 离线整段 IK 与任务约束（2026-12-09）

起点 `e3b919a638d7a2ebfb8a2b80efd1aac1d3cca4d4`。用户确认 JetRover 暂不可用，本轮只用 AutoDL/GitHub；JetRover 同步 `DEFERRED_JETROVER_OFFLINE`，不连接或控制实机。正式[开发计划](model_adaptation/R3A_Development_Plan.md)已原样归档。

`SOFTWARE_IMPLEMENTED / SYNTHETIC_TEST_PASS`：新增独立的 R3-A1 十步固定参考轨迹与有界整段 IK，以及 R3-A2 合成网口任务轴、横向、卡扣方向和有界姿态松弛的优化与独立验收；既有 R2 求解器、源动作解释、云端 LIBERO 和执行门控未改。输出 `[10,5]` 仅为离线候选，保留原生 `[10,7]` 和夹爪意图，位置/姿态原 5 mm/0.10 rad 判据不变，Workspace/碰撞未提供检查器时明确 `NOT_CHECKED`。18 项 R3-A core 定向测试和 13 项 R2 integration 回归通过。7 条合成十步轨迹 × 8 配置共 56 行对照与消融已运行；合成夹具中 R2 与 R3 加权严格通过步数相同，任务模式的姿态松弛不计为完整位姿成功。详见 [R3-A 报告](model_adaptation/09_R3A_Horizon_Aware_Retargeting.md)与结果目录。

`DEFERRED_DATA_UNAVAILABLE / PHYSICAL_MOTION_NOT_RUN`：当前 AutoDL 实例没有原始 41 组 Observation/Action/Shadow、匹配的厂商 Xacro/展开 URDF或 PyKDL。R2-E 的历史 6/41 完整、32/41 首步拒绝**未在本轮复现**；`REAL_VENDOR_MODEL_PASS`、`R2E_41_REPLAY_PASS` 均未取得。下一步须先恢复原始数据和哈希、厂商模型/PyKDL，精确重放冻结 R2-E 基线后，再对同一 41 组动作比较 R3。真实 TCP/网口帧、任务容差、连续路径碰撞和物理执行仍需独立验证。

## 当前增量：R2-E 跨本体离线失败归因（2026-12-08）

在 JetRover 实际厂商 Xacro/PyKDL CPU 环境，逐 Request ID 核验 41 组原始观测、官方 π₀.₅-LIBERO `[10,7]` 响应和原始 Shadow，冻结配置双模式重放均精确复现：6 组完整、32 组首步拒绝、2 组第 5 步拒绝、1 组第 7 步。`BASELINE_REPRODUCED / REAL_VENDOR_MODEL_ANALYSIS_PASS`；测试 integration 57 passed、core 15 passed。原始图像与完整日志仍在 JetRover 仓库外。

`KINEMATIC_SENSITIVITY_PASS / IK_ABLATION_PASS`：首步失败 31/32 仅位置残差超 5 mm，1/32 同时姿态超限。通过/失败组源平移增量中位 4.87/23.71 mm；joint3 的 41 个实际 q0 均距名义 URDF 上限约 0.025–0.037 rad，20/32 首步失败候选触该边界。固定目标换合法 seed 仍 9/41 首步通过；反事实 joint3 内移并重构目标为 12/41，不能解释成实际运动。Position-only 首步 41/41 通过，但 29/41 姿态误差超过 0.10 rad；降低姿态权重后首步 17/41，通过预算 30→300 和多 seed 不变。5→10 mm 容差仅把原候选重标记为 9→18 个通过。原始 5 mm 基线未改。

`FRAME_MAPPING_ANALYSIS_PASS / PASS_WITH_LIMITATIONS`：现有单位映射且源/目标初始朝向一致，使两模式首步参考目标相同；后续真实数据逐步目标位置最多差约 3.10 mm，但完成分布仍相同。合成坐标旋转下两模式目标位置相差 12–33 mm，证明一般不等价。真实源/目标帧、RJ45 TCP、训练时间语义、Workspace/碰撞与实机执行仍未验证；`PHYSICAL_MOTION_NOT_RUN`。详见 [R2-E 专项报告](model_adaptation/08_R2E_Retargeting_Failure_Analysis.md)及其脱敏指标和六张图。下一阶段 R3 应优先研究五自由度任务空间投影、任务轴约束和姿态松弛；本轮没有实现 R3 Adapter，也没有修改模型、协议、驱动或求解器。

## 当前增量：R2-D 厂商模型与 R1.7-Live 真实 Shadow（2026-12-08）

正式实验冻结 SHA `c30dafb6d6c20d40b242c6b6bdcf02fb41292c61`，GitHub、JetRover、AutoDL checkout 与运行中 LIBERO 服务 `source_revision` 已四方核对。JetRover 使用**本次获单独授权的临时只读厂商反馈候选**独占 RRC；原厂整车 `start_app_node.service` 已临时停止，未改永久开机配置，也未发送运动。D405 单腕图像与真实六路原始反馈已构成 `ResearchObservation`，经 SSH 隧道送 AutoDL RTX 5090 官方 π₀.₅-LIBERO `/v1/inspect`；`/v1/infer` 保持 `422 DIAGNOSTIC_ONLY`。历史 R1.7/R2 段落中的“JetRover 暂不可用/真实联调 NOT_RUN”仅指各段发生时，**已由本节实测更新**。

R2-D `REAL_VENDOR_MODEL_SOFTWARE_PASS`：使用实际厂商 Xacro、PyKDL、五关节 URDF，已知 FK、零增量、warm-start、小平移/旋转通过，强姿态、远位置和超限目标被拒绝；厂商模型 FK 回归33项、R2定向13项通过。真实原厂只读服务六路 Pulse 完整，但单次顺序组读跨50.84 ms、无设备时戳；名义 Pulse→rad 不等于物理关节标定。R1.7 离线动作在该 q0 和未标定帧假设下均首步 IK 拒绝，不代表真实任务不可行。

R1.7-Live `LIVE_FEEDBACK_PASS / LIVE_CAMERA_PASS / LIVE_CLOUD_INFERENCE_PASS`：35.54秒连续实验，41/41有效观测得到身份匹配、完整有限 `[10,7]` GPU 响应；另15次观测候选因原始报告过期、序号复用或接收时差超过20 ms被拒绝。稳定 RTT 均值/P95 `0.319/0.372 s`，云端推理均值/P95 `0.113/0.136 s`；首次编译请求约22.1秒。单腕图在云端明确复制为 `duplicated_single_wrist`，**无真实环境相机**。R2 Shadow `PASS_WITH_LIMITATIONS`：41次本地实际 URDF 计算，各模式6次完整十步，32次首步拒绝，其余在第5或第7步拒绝；无物理执行、无连续路径安全证明。云端仍使用八维诊断零 State，真实反馈已传输并用于本地 q0，**没有参与模型状态条件化**。完整运行身份、误差、测试与原始数据位置见[本轮报告](model_adaptation/07_JetRover_Real_Model_R2D_and_R17_Live.md)。

当前仍 `NOT_RUN`：外部环境相机、设备级双相机/图像状态同步标定、RJ45 TCP、源/目标坐标映射、关节物理零点与方向、真实运动执行。`PHYSICAL_MOTION_NOT_RUN`。下一轮如需小幅运动，必须另行核验可运动厂商 bringup 的启动风险与唯一 RRC 所有权，并在现场授权后单独验收；不能把当前只读进程或十步 Shadow 候选当作可执行控制。当前优先保持 R1.7/R2 研究输出和执行器分离，本轮不进入 R3/R4。

## R2 增量：冻结 LIBERO 动作离线跨本体重定向（2026-12-08）

起点原分支 HEAD `a97fccebb1b3b0c4fa49e7cdcf5f6786b155cec7`；本轮不连接 JetRover、不运行真实控制器、不改 R1.7 模型/协议或现有执行门控。R2-A `IMPLEMENTED / SOFTWARE_PASS`：已建立严格的 R1.7 完整 `[10,7]`、OpenPI/checkpoint/processor/统计身份核验，保留原生值并复现 Robosuite v1.4.1 前六维裁剪、平移/轴角缩放、基座增量及旋转左乘、夹爪正闭负开符号语义。固定哈希原厂函数对22行动作进行数值比较，缩放和平移差0，旋转矩阵最大差 `1.3215e-7`。R1.7 时间偏移仍是研究假设，不被解释为训练周期或实机执行时间。

R2-B `IMPLEMENTED / SOFTWARE_PASS`（**合成五自由度测试夹具**）：通用有界参考位姿 IK 复用既有 PyKDL FK 生产接口，支持 position-only、全姿态加权与 warm-start，分别报告位置/姿态残差、关节连续性、限位以及可选 Workspace/碰撞检查。R2-C `IMPLEMENTED / SOFTWARE_PASS`（合成夹具）：源忠实与 TCP 局部两种研究模式、十步假设完美追踪展开、FK 复算与首个失败索引已实现；定向测试 `13 passed`。合成夹具通过不等于 JetRover URDF 运动学通过。

R1.6 基线和 R1.7 单腕复制/离线双图两组**真实模型 GPU 输出**均完成源动作数值解释。当前 AutoDL 无 PyKDL、厂商 URDF/Xacro，因此真实 JetRover 五自由度 IK 候选、Chunk Completion Rate、位置/姿态残差、Workspace/碰撞可行性 `NOT_RUN`；不得用合成测试值填充。真实 JetRover 验证：`NOT_RUN — Deferred by user; JetRover unavailable.` 源 Panda 当前位姿、源/目标帧对应、真实 RJ45 TCP、训练动作时间间隔未核定；全部输出 `offline_only=true / research_only=true / hardware_validated=false`，不产生可执行 `RobotActionChunk`。证据、数据哈希、接口与 R3 前置问题见 [R2 专项报告](model_adaptation/06_Training_Free_Retargeting_R2.md)。

## R1.7 增量：可选双相机协议与 LIBERO 云端推理（2026-12-08）

`IMPLEMENTED` / `SOFTWARE_PASS`：研究协议可接收明确角色的单腕部或腕部+环境 RGB；旧 `real_rgb` 单图仍可读，LIBERO Backend 只在显式开关下将其当作腕部。ROS2 观测节点新增可选环境相机订阅与最多8帧的最近邻缓存，腕部/状态原有0.5秒时效与20毫秒差阈值不变，环境相机独立初始50毫秒窗口；过期、重复/倒退、不同步或时钟语义未核验时默认省略并记录原因。云端按角色绑定官方双视觉槽；单图复制仅在模型输入构建阶段发生，保留来源及降级证据。新增独立 `pi05_libero` 研究 Backend，原 Base 后端及既有 `/v1/infer` 安全门控保持；LIBERO 的 `/v1/infer` 为 `422 DIAGNOSTIC_ONLY`。

`GPU_PASS`（**离线 HTTP、非 JetRover 实机**）：AutoDL RTX 5090 上，固定官方 LIBERO 权重、同 checkpoint 的 quantile 统计与官方 Policy 实际加载。临时回环8006的 `/v1/inspect` 在历史腕部图单图复制模式和“历史腕部图+合成外部图”模式均返回完整有限 `[10,7]`。首次请求 HTTP RTT 21.689秒/Policy 21.623秒（含编译），第二次0.219秒/0.122秒；不将单次后续值视为稳态分布。动作保留原值、六维 JetRover 映射未开发；八维 State 为明确的诊断零值，固定配置的动作预测不使用其数值。`time_offsets_s` 是研究用20 Hz评估占位，训练动作周期仍未知。详细技术、测试与运行边界见 [R1.7 专项报告](model_adaptation/05_Pi05_LIBERO_Dual_Camera_HTTP_R17.md)。

AutoDL 固定环境的协议/服务/采集核心回归 **145 passed**；ROS2 节点级测试因该环境无 `rclpy` 未运行，不能算软件通过或硬件失败。

真实 JetRover 腕部相机采集、环境相机接入、两相机时间同步、JetRover→AutoDL SSH 联调、机械臂运动本轮均为 `NOT_RUN — Deferred by user; JetRover unavailable. Requires separate authorization.` 下一轮实机需分别核验两路 frame ID/源采集时间与时钟域、相机间实际 skew、腕部-真实反馈 skew、掉帧/重复帧降级、2图请求大小、隧道延迟和身份关联。R2-A 现有可靠的**模型研究输出接口**，尚无物理可执行动作或跨本体可行性结论。本轮到此停止，不进入 R2-A/R2-B。

## R1.6 增量：π₀.₅-LIBERO 真实 GPU 推理（2026-12-08）

`PASS_WITH_LIMITATIONS`：AutoDL 新实例 RTX 5090 / JAX CUDA 0.5.3 已运行 GPU JIT；官方 `pi05_libero` checkpoint 的16个对象共12,439,085,481字节，统计 SHA256 与 R1.5 官方文件一致。固定 openpi-RLT `c1e40ac` 的 `create_trained_policy()` 完整恢复 LIBERO 权重，在 `cuda:0` 执行真实推理并返回有限的 `10×7` 动作。第二次受控运行加载37.76秒、首次编译/推理20.96秒，随后五次约0.060–0.073秒；JAX 分配峰值约7.14 GB，`nvidia-smi` 采样最高约8812 MiB。Base checkpoint、原有后端和 JetRover 均未改动。完整证据与动作样本见 [R1.6 专项报告](model_adaptation/04_Pi05_LIBERO_Real_GPU_R16.md)。

**关键契约更正：**`discrete_state_input=False` 使八维 State 不进入语言 token；π₀.₅ 模型分支也不使用连续 `state_proj`。官方处理器确实归一化 State，但固定噪声实验中处理后的 State 差值0.2035、动作差值0；改语言、外部图和腕部图则分别有非零动作差异。因此该 checkpoint 在当前配置的**模型预测不受 State 数值条件化**。R1.5 的错误推断已更正。以上仅用合成图像，不是任务能力或 JetRover 适配验证。R2 可启动离线接口和可行性研究；双视角来源、训练动作时间间隔、源/目标坐标转换及真实跨本体效果仍待验证。

## R1.5 增量：π₀.₅-LIBERO 契约恢复（2026-12-07）

`SOFTWARE_PASS`（处理器离线）/ `BLOCKED`（实际策略推理）：固定 openpi-RLT `c1e40ac` 的 `pi05_libero` 配置为八维状态、双实图、10 步预测、模型内部 32 维动作，经官方 LIBERO quantile 统计和输出变换成为 `10×7`。只获取并核验 1,914 字节官方统计；使用固定环境在 CPU 实际运行官方 Input/Normalize/Tokenizer/Padding/Unnormalize/Output 变换，合成状态与合成动作数值检查通过。完整契约、物理语义与证据见 [R1.5 专项报告](model_adaptation/03_Pi05_LIBERO_Official_Contract_R15.md)。

AutoDL 本次只有 `pi05_base` 权重、没有约 11.58 GiB 的 `pi05_libero` checkpoint，且 JAX 当前仅见 CPU、`nvidia-smi` 无设备；因此**没有**真正的 LIBERO 权重加载、GPU forward、状态扰动敏感性或 checkpoint/统计同源核验。现有 Base 诊断 Backend 未改，JetRover 未连接/运动。R2 应先解决 LIBERO checkpoint/GPU 和双视角输入契约，再做离线 JetRover 状态映射与任务空间动作重定向；当前输出不得进入执行器。下文 Task 02 的“本轮未启动 VLA 研究开发”仅适用于 Task 02 当时。

## Task 02 增量：厂商单一驱动真实反馈候选（2026-12-07）

`IMPLEMENTED` / `SOFTWARE_PASS` / 原厂机械臂及夹爪控制与反馈共存 `PASS_WITH_LIMITATIONS`：基于实际厂商 `ros_robot_controller` 节点及 SDK 固定哈希，在隔离 overlay 中集成持续六路真实 Pulse 读取。保留原厂臂、夹爪、底盘、停止/扭矩回调与 `/controller_manager/servo_states` 目标缓存；同一 Board 增加写锁、有限读取事务、CRC/回复 ID/命令检查、迟到回复隔离和普通错误后的持续采集。默认关闭，可显式配置 1–20 Hz，候选默认10 Hz。`raw_feedback`、`feedback/status`、`feedback/pulse_state` 格式与现有上层兼容；历史值只作诊断，不补成当前数据。协议没有请求 nonce 和设备采样时钟，严格内层回复归属与物理角度标定仍未证明。

JetRover 精确源码假串口/上层契约测试 **13 passed**，已有反馈与手眼测试回归 **34 passed**，`ros_robot_controller` 独立 `colcon` 编译 PASS；候选源码、安装文件哈希一致，路径见[集成审计、测试与现场步骤](real_operation/VENDOR_FEEDBACK_INTEGRATION.md)。用户现场授权后临时停止原厂 bringup：先运行候选只读单节点，**10分钟 5976/5976 组六路完整、9.959 Hz**；再经单独授权于14:42运行候选完整厂商 bringup，唯一持有 RRC，原厂控制 Topic 与真实反馈共存。完整模式3分钟监视 **1764/1769 组完整**，5组异常被标无效后采集持续。现场获批原厂接口的 ID1 目标 550 Pulse、六路目标 `[900,400,200,180,500,500]` 与夹爪 ID10 目标550 Pulse：真实读回分别升至约551、`[896,396,193,181,498,499]`、540 Pulse。最初一次 `ros2 topic pub --once` 向550未改变目标缓存，随后用 DDS 订阅等待与3秒 keep-alive 复测成功，不能计入首次成功。底盘0.05 rps短时试验现场未见运动，物理位移 `NOT_RUN`；反馈关闭/5/20 Hz对照及长期稳定性仍未完成。原厂位置服务偶发 `success=True` 但空 `position`，需调用方检查字段。源码与实际运行候选的边界见专项文档；本轮不开展后续 VLA 研究。

## 当前事实与下一阶段入口（2026-12-07）

Task 02 起点：JetRover 本地及 GitHub 原分支均为文档提交 `6488d7061b3e02a559b4cd349b8b60caf00fb9e6`，工作区干净。**Git HEAD、已准备冻结包、实际运行进程是不同版本概念。**12月7日14:29前原厂 `ros_robot_controller` 是 `/dev/rrc→ttyACM0` 唯一打开者（节点源码 SHA256 `4d37d84c…`）；现场授权后先切为候选只读单节点，再于14:42切为候选完整 bringup。最后只读核验时完整候选仍运行、原厂 `start_app_node.service` inactive，唯一 RRC 打开者为候选；该快照不代表重启后状态。下列旧增量段落保留各自日期的证据，其中“当前”“待部署”“未采集”等措辞仅适用于当时，不覆盖本节。

| 能力 | 实现与验收 | 当前边界 |
| --- | --- | --- |
| SmolVLA Base | `LIVE_PASS`：2026-11-24 真实端云诊断 52/52 已上传请求，`50×6` 原生动作返回；processor 离线实测 `SOFTWARE_PASS` | 实际 checkpoint 仅有 SO-100 三组 action 统计，缺标准 state/action 键；固定处理器的该配置未执行有效统计变换。源动作物理语义与 JetRover 映射未知，未执行。 |
| π₀.₅ Base | `LIVE_PASS`：2026-11-30 实时 JetRover 观测经 GPU `/v1/inspect`，97/97 已上传请求返回有限 `50×32`；45秒主实验 RTT mean/P95 0.290/0.418 s，Adapter 推理 mean 0.131 s | 真实六路反馈已进入 Observation/协议，模型 Backend 仍使用**六维诊断零 State**；无统计归一化、物理 Action Adapter 或执行授权。最终 VLA 未定。 |
| 机械臂与真实反馈 | `IMPLEMENTED` / `SOFTWARE_PASS`：研究驱动支持六路真实 Pulse、异常轮无效标记和继续采集；`LIVE_PASS` / `PASS_WITH_LIMITATIONS`：研究驱动历史 Jog/SET 及本轮厂商候选的原厂接口目标与真实 Pulse 增量已验证，14张手眼样本依赖真实反馈 | 当前临时运行的是厂商集成候选**完整 bringup**，不是独立研究驱动。普通读取异常未永久暂停本次采集；延迟回复的严格事务身份仍不可证。历史 READ_TIMEOUT、DEVICE_ERROR 证据保留。 |
| 厂商驱动内持续反馈候选 | `IMPLEMENTED` / `SOFTWARE_PASS`：隔离包13项定向测试及增量编译通过；10分钟只读静态反馈 `LIVE_PASS`；完整 bringup 原厂机械臂/夹爪接口与反馈共存 `PASS_WITH_LIMITATIONS` | 底盘物理移动现场未见，标为 `NOT_RUN`；0.1秒读超时下有少量无效轮，原厂位置服务可偶发返回空位置；反馈关闭/5/20 Hz与长时运行对照未做。见[专项证据](real_operation/VENDOR_FEEDBACK_INTEGRATION.md)。 |
| D405 与手眼 | 真实 RGB/CameraInfo、14张样本采集 `LIVE_PASS`；初版 `T_link4_camera` `PASS_WITH_LIMITATIONS` | 24 mm 方格、11张求解/3张留出；平移 [-72.36, 0.25, 94.52] mm、四元数 xyzw [-0.02442, 0.02067, -0.68875, 0.72429]。留出固定棋盘一致性 3.53 mm / 0.56° RMS，跨 Session 约6–7 mm；`sample_0013` 可疑。用户接受为初版，物理绝对精度未独立验证，标定优化暂时冻结。见[正式报告](real_operation/calibration/HANDEYE_INITIAL_RESULT_20261202.md)。 |
| Workspace 基线 | `IMPLEMENTED` / `SOFTWARE_PASS`：URDF/Xacro、FK/IK、参数化 IDC 场景、任务可达性、全臂碰撞、RRT-Connect、多起点、shortcut/轨迹优化与 RViz/历史仿真 | 标准方法及仿真结果不是已成立的论文创新；未验证真实整机碰撞安全、RJ45 TCP 或任务成功率。 |
| 专家程序、数据、训练 | 历史确定性固定轨迹拔出有实机证据；JetRover Dataset Schema/校验器 `IMPLEMENTED` / `SOFTWARE_PASS` | 视觉引导通用拔出专家、正式示教数据集、JetRover 专属 VLA checkpoint、后训练及 VLA 实机闭环均 `NOT_RUN`。Schema 不等于有效训练数据。 |

**当前阻塞与路线：**工程 P1 厂商单一 Board 反馈候选已软件实现并在本次临时进程实机验证；P2 的原厂机械臂/夹爪控制与真实反馈初步共存，底盘物理位移、长时间稳定性和原厂位置服务偶发空值仍有边界。候选尚未成为永久开机部署；用户认为底盘位移暂非项目重点，本轮不扩大试验。研究 R1 为公开数据集与预训练 VLA 的 State/Action Contract 调研；R2 为跨本体状态映射和动作重定向可行性；R3 为公开轨迹离线六自由度到五自由度转换；R4 为工作空间约束下的动作适配/规划；R5 为真实 IDC 操作验证。离线 R1–R3 可与工程验收并行，**本轮未启动 VLA 研究开发**。优先探索冻结权重、无 JetRover 后训练路线；自身示教与后训练为备选，历史 SmolVLA 文档中的“主推荐后训练”只代表当时判断。方法及模型选择待后续用户 Instruction。

验收词汇：`IMPLEMENTED`=代码已实现；`SOFTWARE_PASS`=软件/模拟测试；`LIVE_PASS`=真实硬件通过；`PASS_WITH_LIMITATIONS`=限定条件下通过；`NOT_RUN`=未执行；`BLOCKED`=存在前置阻塞；`PLANNED`=计划。同一能力须同时注明实现层级和实机边界。

## 2026-12-02 增量：手眼初版外参与下一阶段

**SOFTWARE_SOLVED / INTERNAL_VALIDATION_PASS_WITH_LIMITATIONS / PHYSICAL_ACCURACY_UNVERIFIED：**已将两次连续采集因驱动重启分开的 `handeye_session_002` 与 `_003`（各 7 张）无损复制为仓库外 `handeye_session_002_003_merged`，依采集顺序编号为 `sample_0001`–`sample_0014`，保留原始 Session 和逐样本来源映射。两组均使用实测 24 mm 方格、9×6 内角点、相同 D405 内参、`link4`、URDF 与舵机配置。正式 Horaud 求解的初版 `T_link4_camera` 平移为 **[-72.36, 0.25, 94.52] mm**，四元数 `xyzw` 为 **[-0.02442, 0.02067, -0.68875, 0.72429]**。11 张求解、3 张留出验证的固定棋盘位姿一致性为平移 RMS 3.53 mm、旋转 RMS 0.56°；跨 Session 验证约 6–7 mm，`sample_0013` 为可能异常值。用户确认棋盘采集过程中未移动。该结果作为可追溯的**初版候选外参**保存，不宣称毫米级物理精度或关节已物理标定。完整矩阵、文件哈希、数据位置和局限见 [手眼初版结果](real_operation/calibration/HANDEYE_INITIAL_RESULT_20261202.md)。

下一阶段先将真实六路 Pulse 读回最小化融入厂商驱动，保留机械臂与底盘原控制路径以及 RRC 唯一串口所有者，并实机验收控制、真实反馈和故障行为；其后开发拔网线专家程序及示教数据采集。真实 Pulse 不等于已物理标定的关节角或准确的底盘全局位姿。历史 Teach CLI 授权到期与采集器重启序号问题本轮不开发，后续研究驱动不作为目标部署路径。

## 2026-12-02 增量：Stage 1 反馈持续采集修订

用户要求一次或连续通信异常均不得自动暂停采集。源码 `cf2a5ae5` 已在现有 ExperimentalReadbackGate / ContinuousFeedbackCollector 上实现：每次错误使该轮六路报告无效，记录错误 ID、TX/RX、时间及诊断事件；本轮继续读取后续 ID，下一轮按原20Hz调度继续。移除连续3次错误暂停条件。逐路 `last_valid` 保存最近有效 Pulse 与接收时间，坏样本不覆盖；`raw_pulses` 仍只在最新六路完整有效时发布，旧值仅以独立字段展示。无回复后的同 ID 首个回复作为归属不确定的探测样本丢弃并记录；协议缺少请求序号和设备采样时间，因此仍不能宣称严格的内层新鲜度证明。运动入口仅接受当前完整且新鲜的六路快照，无效时拒绝当次运动，采集不停止。

JetRover 假串口与隔离 ROS2 定向测试 **70 passed**，`cable_robot_control` 增量编译通过；准备包 `general_motion_cf2a5ae5c63b11fe7f9e1a846fb50b3f4cb13289_continuous` 清单40/40哈希匹配。**新包未启动、实机连续多次 Jog 未验收。**当前原服务 `idc-general-motion-cc76032d.service` 仍为 PID7399、`Restart=no`、唯一 `/dev/rrc` 打开者。源码同步和软件测试不改变该进程的运行代码。

## 2026-12-01 增量：首次 20 Pulse Jog 后 ID3 读回超时

**MOTION_AND_REAL_FEEDBACK_PASS / CONTINUOUS_FEEDBACK_PARTIAL：**运行中的 `57c68695` 冻结包在 14:20:38.861846+08:00 将 ID1 目标520 Pulse、时长2秒的位置帧写入唯一串口；14:20:40.882519 真实反馈512 Pulse，随后故障轮 ID1 为516 Pulse。命令 `REPORTED`，证明手动运动和真实读回在本次试验中成立，不代表到位或物理精度标定。

首次故障于 14:21:13.865409+08:00 记录，约在运动帧后35.004秒、`REPORTED` 后32.983秒。故障轮序号2708，ID1/2位置读回分别2.554/2.566 ms且CRC有效；ID3查询 TX=`aa5505020503d3`，RX=null，100.241 ms 后 `READ_TIMEOUT`。采集器转 `PAUSED_NO_QUERY`；`command_errors=0`、该轮调度迟到1.331 ms、唯一串口进程PID17344，内核日志在故障前后无USB事件。现有证据不支持将故障归因于运动队列竞争，也不足以断言 ID3 舵机、RRC 固件或USB链路哪一层丢失回复。历史20Hz静/动态正式窗口50秒、6018次查询全成功，但动态结束约1074秒后曾出现ID10 `DEVICE_ERROR`；连续读回长期可靠性此前就未验收。

原始证据保留在仓库外 `<ROBOT_PROJECTS>/real_operation_evidence/general_motion_57c6869521d6152b8b9d7f992143680e779dd4c4_manual/` 的 `general_motion_events.jsonl`、`fault_events.jsonl`、`fault_d618fb18ba5f4cbfbed124c016303f4c.json`，完整 systemd journal 可按服务 `idc-general-motion-manual-57c68695.service` 读取。100 ms 截止已明显大于历史P99和Max读回延迟，当前无证据支持盲目增大或在同一串口会话内自动重试。已最小修复：即使运动命令已 `REPORTED`，后续读回 gate 故障也立即撤销运动授权并记录原始 `READ_TIMEOUT`；保持暂停、不混用潜在迟到回复。提交 `cc76032d` 已在 JetRover 以假串口和隔离 ROS 域完成 **68 passed** 定向测试，控制包增量编译通过，新冻结包 `general_motion_cc76032d4edcbb66046c92433a179ffe76eaa9b6_read_timeout_guard` 40/40哈希匹配。新包未启动；旧服务仍为PID17344，重复运动验收仍 NOT_RUN。若需恢复读回，不能只在当前会话解除故障；必须由现场确认并批准新通信会话的建立与只读验收，且单纯重启进程不能证明控制板内部已清除迟到回复。

## 2026-12-01 增量：Stage 1 手动运动接口简化

上次实机 `STEP 10` 因首测 5 Pulse 限制被拒绝；`STEP 5` 的 ID1 505 Pulse 帧已通过现有 SDK 写入串口，真实反馈却仍约499 Pulse，随后旧版到位门控报 `SETTLE_TIMEOUT` 并发送 STOP。与历史成功运动帧对照，位置指令格式一致；舵机未响应的具体原因仍未知，不能将 `SENT` 当作实际运动。

当前源码已移除首测 5 Pulse、总位移、速度和窄 Pulse 范围约束，保留 SDK 0–1000 Pulse 范围、有效六路反馈、串口写入检查、唯一驱动、现场授权及 STOP。CLI 支持 `STEP 20`、`DUR 2.0`、Jog 与六路 `SET`；时长结束后以真实反馈报告 Pulse 与偏差，未到位不再触发通信故障。提交 `57c68695` 已同步 JetRover；ROS2 隔离假串口等定向测试 **21 passed**，`cable_robot_control` 独立 overlay 增量编译成功，CLI 入口可解析。从该提交生成 `general_motion_57c6869521d6152b8b9d7f992143680e779dd4c4_manual` 冻结包，40/40文件哈希一致，配置六路0–1000 Pulse、时长0.02–5秒。**新包仅准备，未启动。**旧 `8fe7e71` 研究驱动仍是 PID15638、`Restart=no`、唯一串口所有者；本轮未重启驱动或执行实机动作。操作说明见 [Motion/Feedback API](real_operation/MOTION_FEEDBACK_API.md)。

## 2026-12-01 增量：Stage 1 研究驱动首次实机启动

**READ_ONLY_LIVE_PASS / MOTION_NOT_RUN / CALIBRATION_NOT_RUN：**经用户本次开机现场授权，先核对 `/dev/rrc→ttyACM0`、USB `1a86:55d4`/序列号 `5A25000846`、厂商串口唯一进程的父进程与命令路径，再设置仅 `/run` 生效的 `start_app_node.service Restart=no`。只向本次核验的厂商串口子进程发送 SIGTERM，确认父级 bringup 仍 active、`NRestarts=0`、串口释放后，启动独立 `idc-general-motion-feedback-8fe7e71.service`。研究进程成为唯一串口打开者，Socket 权限0600；没有修改永久服务或厂商源码。

正式冻结包来源 `8fe7e7178bd9096c15fd02c5dcf3d50fd579a88d`，40/40文件哈希一致；现场首测策略存于仓库外，六路 Pulse 边界为 ID1 `[498,508]`、ID2 `[759,769]`、ID3 `[5,21]`、ID4 `[212,225]`、ID5 `[499,501]`、ID10 `[498,500]`，单次及总变化最多5 Pulse、最高5 Pulse/s、时长1–1.5秒、到位容差2 Pulse。这些是根据历史实测邻域制定的保守**候选**，不是物理限位标定；当前真实姿态、运动方向和工作空间仍须现场确认。

只读验收：`raw_feedback`、`feedback/status`、`feedback/pulse_state` 均收到消息，六路顺序 `[1,2,3,4,5,10]`、示例实际 Pulse `[500,764,9,219,500,499]`，`feedback.valid=true`、gate/motion fault 均空、`motion_permission=false`。CLI `P` 又读到六路有效值（夹爪在498–499间波动），没有命令历史。独立 D405 服务 `idc-stage1-d405-8fe7e71.service` 已启动，真实 RGB 与 CameraInfo 均为848×480、`rgb8`、`wrist_color_optical_frame`。**尚未由本代理发送运动/扭矩命令或按 C 采集。**现场操作员下一步只做经审核的 ID1 5 Pulse Jog，检查真实反馈和稳定状态，再试采3–5组棋盘样本。厂商控制路径在研究模式下暂不可用；不自动恢复原驱动。

## 2026-12-01 增量：通用位置运动与真实反馈 API

### Stage 1 T1/T2 部署核对与最小 CLI 修复

**SOFTWARE_READY / PHYSICAL_NOT_RUN：**JetRover 与远端原分支同为 `2acfe6e`、工作区干净。厂商服务 active/Restart=always，厂商进程单独打开 `/dev/rrc`；研究反馈服务 inactive。已有三个研究反馈 `feedback.json` 都未配置通用 Motion Socket/限位，`runtime/motion_api` 目录也未建立，故 `driver.sock` 不存在；这不是 CLI 键盘解析失败。用当前源码和厂商 SDK 在 `/tmp` 成功生成40文件诊断冻结包，验证通用控制器/Socket/配置会进入包；示例限位及 `/tmp` Socket **不能用于实机**。CLI 现启动前探测服务，缺失时直接报 `DRIVER_NOT_RUNNING` 并退出；服务可达时显示真实反馈有效性。新旧 ROS2 overlay 中有同名 `cable_robot_control`，必须核对 `ros2 pkg prefix` 指向新 overlay。正式包仍待现场审核限位后冻结；驱动切换、实际 Pulse、Jog/SET、标定样本与外参均 NOT_RUN。完整现场步骤见[Motion/Feedback API](real_operation/MOTION_FEEDBACK_API.md)，先验收单关节运动及反馈，再开始3–5组试采样。

提交 `e4a2c14` 已同步 JetRover 并重测：30项定向 pytest PASS；`cable_robot_control` 独立 overlay 增量编译1包 PASS；干净 shell 中 `ros2 pkg prefix` 分别解析新控制包和既有手眼采集包，两个可执行入口均存在。实测缺失 Socket 时 CLI 输出 `DRIVER_NOT_RUNNING`，退出码2，不进入键盘提示。以该最终源码重新生成40文件 `/tmp/idc_general_motion_packaging_diagnostic_e4a2c14/`，清单40/40哈希匹配、Socket/限位参数均写入，仍仅供打包诊断。只读复核厂商进程独占串口，未开第二驱动或下发运动。

软件准备补充：已建立仓库外 `<ROBOT_PROJECTS>/runtime/motion_api/`（`ubuntu:ubuntu`、0700）；`driver.sock` 仍不存在，须由经现场审核后启动的唯一研究驱动创建。此前“目录不存在”是准备前快照，不再是当前状态。

**IMPLEMENTED / MOCK_PASS / PHYSICAL_NOT_RUN：**在现有 `UnifiedFeedbackNode` 中增加默认关闭的通用位置模式，保留原始六路约20 Hz反馈、单一 RRC Board、顺序事务队列和历史哈希绑定 A→B→A 模式。Motion API 使用仅限同 UID 本机连接的私有 Unix socket、显式现场授权记录、交互确认、随机会话 token、到期/撤销与逐条校验；没有把多个厂商节点共用的 `/servo_controller` 当作授权凭据。反馈 API 继续提供原始报告和状态 Topic，并新增六路 Pulse/主机回复时间/有效性/故障摘要 Topic。`teach_research_cli` 复用 Teach 的 `SET`、Jog、STEP、DUR 解析，以真实反馈初始化 Jog，提供 P/STOP，分别报告命令接收、串口发送、稳定及异常。`handeye_collect` 保持只读，未改标定算法。

命令按真实六路新鲜 Pulse 检查关节范围、单步/总位移、速度、时长和故障；发送后要求连续稳定反馈且目标偏差达标，不把串口写入当作到位。反馈中断、调度超时、异常跳变、未稳定、发送/停止失败会撤销权限并尽力通过同一事务队列发送停止帧，锁存故障，不自动恢复。示例限值仅为软件约束，**尚未核准具体现场物理安全范围**。JetRover 临时目录中的候选源码完成 31 项纯软件/模拟串口/历史 A/B/隔离 ROS 域测试，独立 `cable_robot_control` overlay 增量编译通过；测试没有打开真实串口。当前运行仍为重启后的厂商驱动，研究反馈和通用运动服务均未启动，**本轮没有实机动作或 C 标定样本**。复现及权限边界见[Motion/Feedback API](real_operation/MOTION_FEEDBACK_API.md)与[相机标定流程](../camera/calibration/README.md)。下一步需审核冻结包内实际限位并取得本次开机现场授权，再切换唯一串口拥有者，完成小幅运动、真实反馈及 C 采集验收。

最终提交 `5d359743` 已在 JetRover 同步并以仓库源码重测：定向 pytest **28 passed**（显式将仓库 `vla_protocol/src` 加入 PYTHONPATH，关闭无关 ROS pytest 自动插件）。从该提交增量编译 `<ROBOT_PROJECTS>/runtime/ros2_general_motion_overlay/`，1 包成功；`ros2 pkg prefix`、`teach_research_cli --help` 通过。只读复核仍是厂商 PID 3808 独占 `/dev/rrc`，研究反馈服务 inactive，研究 Topic 不存在。以上是软件验收，物理运动仍 NOT_RUN。

## 2026-12-01 增量：Teach CLI 与真实反馈并行能力核验

**BLOCKED / MOTION NOT_RUN：**JetRover 当前在重启后的厂商模式，`start_app_node.service` 为 `Restart=always`，厂商 `ros_robot_controller` 单独持有 `/dev/rrc`；研究反馈服务 inactive，`/idc_vla/real/raw_feedback` 不存在。项目分支与远端同为 `2589d5d`，工作区干净。独立 ROS2 overlay 中的 `handeye_calibration` 已安装，但本轮未启动 D405 或采集。没有切换驱动、调用运动/扭矩接口或采集标定样本。

厂商模式的控制路径仍在：Teach `SET`/Jog → `/servo_controller` → `controller_manager`/`ServoManager` → `/ros_robot_controller/bus_servo/set_position` → 厂商节点 → 唯一 RRC 串口。`/controller_manager/servo_states` 来自 `ServoManager` 目标位置缓存，不是实际舵机反馈。已部署研究反馈包与厂商源码不同，需替代厂商串口进程才能读取六路原始 Pulse；其 `readback_maintenance=true` 关闭传统 `bus_servo/set_position` 订阅，`UnifiedFeedbackNode` 只接受 `/idc_vla/real/feedback/reviewed_servo_command`，现有 `MotionPolicy` 仅授权哈希绑定的 A→B→A，拒绝自由 `SET`/Jog。Teach 默认 `readonly=true`；即使设为 false，上游 `controller_manager` 的 `/servo_controller` 订阅也可能使 CLI 误判“已发送”，不能当作舵机实际运动成功。`handeye_collect` 只订阅研究 raw/status，不读取目标缓存，因此当前两种模式都不能直接满足“Teach 移动、C 保存真实反馈”。

最小兼容方案：保留 Teach 的交互命令和独立只读采集，增加**专用标定运动入口**，由唯一研究驱动在已有串口事务队列内执行；将逐条目标限制为新鲜六路反馈起点、明确的关节/夹爪范围、步长、速度与时长，并要求限时现场授权及故障即停。不能把七个现有发布者共用的 `/servo_controller` 直接接到串口，或放宽现有 A/B 审核门控。先完成命令来源隔离、错误/边界软件测试和增量编译，再请用户现场审核驱动切换与小幅运动；详细操作边界见[手眼标定说明](../camera/calibration/README.md)。本轮只完成核验和文档记录，未开发新运动控制算法或修改驱动。

## 2026-11-30 增量：JetRover × π₀.₅ 实时端云联调

**PASS_WITH_LIMITATIONS：**在现场用户确认后，复用已部署的 R1-F1 反馈冻结包完成唯一串口拥有者切换；没有重新开发底层驱动。短时只读验收 150/150 组六路完整反馈、状态 73/73 有效，原始轮询约 20.21 Hz、状态发布约 9.90 Hz，运动权限 false。JetRover 新采集 D405 RGB + 六路真实反馈诊断 + Language → `ResearchObservation` → SSH/HTTP → AutoDL π₀.₅ GPU → 完整 `50×32` 原生动作 → JetRover 校验记录，**97/97 个已上传请求成功**，没有执行器连接。当前厂商 `ros_robot_controller` 已按授权退出，研究反馈进程为 `/dev/rrc` 唯一拥有者；临时 `Restart=no` 位于 `/run`，重启后必须重新核对，不能直接启动第二驱动。

45 秒主实验 63/63 成功，RTT mean/P50/P95/max 为 0.290/0.267/0.418/1.004 秒；π₀.₅ Adapter 推理 mean 0.131 秒，实际吞吐 1.393 Hz；RGB/Depth 订阅约 26.78/21.01 Hz，反馈轮询约 20.00 Hz。另一次 30 秒补充实验 32/32 成功，10 次观测构建拒绝均为 RGB 接收年龄超过 0.5 秒；其中一次 RTT 6.975 秒、模型 Adapter 推理 0.123 秒，差额原因未定位。首次 JAX 编译时间来自先前单独探针，不属于本次已预热实时数据。完整指标、限制、命令和原始数据哈希见[专项实验报告](real_operation/experiments/pi05_live_20261130/experiment_report.md)。

客户端仅增加显式模型 ID、120 秒可配置请求期限、原生动作身份/维度检查和更明确的新鲜度拒绝原因；协议、正式 `/v1/infer` 拒绝与运动门控均保持。实际 `/v1/infer` 再测为 HTTP 422 `DIAGNOSTIC_ONLY`；云端固定资产清单重新核验 **30/30 SHA256 OK**。云端 Backend 继续把模型状态固定为**六维诊断零值**；真实反馈已采集和传输，尚未成为经训练契约验证的模型状态。未进行物理手眼标定、示教采集、动作映射、机械臂运动或闭环执行。下一阶段为 JetRover 本地手眼标定、视觉辅助拔出专家程序及示教数据采集；暂不扩展云端模型。

## 2026-11-30 增量：新 JetRover 环境与手眼标定软件

本节为最新小车端状态。沿用 `feat/real-operation-pipeline`，不修改 π₀.₅ 云端模型。各结果不得解释为真实物理手眼标定完成。

| T0–T6 项目 | 状态与证据 |
|---|---|
| T0 目录审计 | PASS_WITH_LIMITATIONS：`Cable_robot` 24M、`ascam_ros2_ws` 26M、`real_operation_backups` 580K、`real_operation_deployments` 1.7M、`real_operation_evidence` 123M、`real_operation_references` 41M、两份录像脚本各约8K。`stage1_camera_build` 104K、`stage1_camera_install` 288K 在新 overlay 启动成功、检查无服务/进程/环境引用后删除，约392KiB。其余均保留，尤其运行按键适配依赖 deployments，证据/备份具有科研价值。新建 `runtime/`、`data/calibration/`；无其他迁移。清理前后顶层结构仅移除上述两项并新增两项。 |
| T1 新机环境 | PASS：Ubuntu 22.04.4 aarch64 / Python 3.10.12 / ROS2 Humble；`/dev/rrc→ttyACM0`，厂商 `ros_robot_controller` 独占；D405 实机 RGB/Depth/CameraInfo 已只读核验。四包在独立 overlay 编译通过，`ros2 pkg prefix` 和新 `handeye_collect` 入口通过。PyKDL及独立 `urdf-parser-py==0.0.4` 可用；ROS apt 索引签名异常未绕过。 |
| T2 历史交互控制与反馈 | AUDITED / MOTION NOT_RUN：历史 Teach CLI 有 Jog/STEP/DUR/IK，但依赖厂商缓存状态和厂商驱动。当前 `unified_feedback_node` 提供原始六路诊断，`MotionPolicy` 只准哈希绑定的 A/B 轨迹，不支持人工任意 Jog。未扩展运动授权、未切换串口拥有者、未启动手臂运动。审核方案见[标定流程](../camera/calibration/README.md)。 |
| T3 D405及棋盘 | PASS_WITH_LIMITATIONS：D405 安装 `link4` 由用户确认。`rgb8`/`16UC1` 848×480、有 CameraInfo 与时间戳。RGB rectified 使用 P+零D。普通9×6内角点、名义10mm；CLI询问实测参数，PnP与重投影/编号相位检查已实现。实物棋盘检测 NOT_RUN。 |
| T4 只读采集 | IMPLEMENTED / REAL_CAPTURE NOT_RUN：终端 C/Q、反馈有效性/稳定性/序列/新鲜度及图像检查、RGB/可选Depth、原始Pulse、名义rad、`T_base_link4`、`T_camera_target`、manifest/URDF/配置固化与 SSH 预览均已编码。当前厂商驱动在运行，没有研究反馈；无图像/反馈试运行正确拒绝，无有效实机样本。设备曝光与舵机采样时间不可证。 |
| T5 离线求解 | PASS（合成软件）/ PHYSICAL NOT_RUN：Mac 无ROS/GPU环境中已知变换、独立验证集、退化姿态拒绝、合成棋盘和完整session输出等6项测试通过。Tsai/Park/Horaud、样本检查、异常报告、YAML/JSON 输出已实现。真实数据求解与物理误差验证尚未运行。 |
| T6 文档与部署 | 此节、环境入口、[相机入口](../camera/README.md)和[标定说明](../camera/calibration/README.md)已更新；小车反馈门控4项纯软件测试通过。后续提交/推送结果以 Git 实际输出为准。 |

**下一步关键门槛：** 现场审核单一 RRC 拥有者切换与人工 Jog 授权扩展，再做精确限幅/故障软件测试及受监督采集。当前软件没有可用的真实反馈与人工运动组合，不能宣称25–30组标定数据已获得。收集后需复核名义FK误差和真正的物理基准。阶段性精度不等同于反馈物理标定。完整命令和数据格式见[手眼标定流程](../camera/calibration/README.md)。

## 2026-11-30 增量：π₀.₅ Base 云端诊断推理

新 AutoDL 实例上，openpi-RLT `c1e40ac360185778c98cf20da2820e22d2d415e7`、Base 权重与 Tokenizer 已核验；独立 `venvs/pi05` 按 `uv.lock` 安装。RTX 4090 D 上官方 Orbax 恢复、JAX CUDA 与真实 GPU 推理通过。保存的 D405 RGB/语言输入经官方 Resize/Tokenizer/Mask/Padding，完整原生 `50×32` 动作有限值。新增配置可选 `pi05` Backend，服务器本地和 SSH 隧道 `/health`、`/v1/inspect` 均通过；规范 `/v1/infer` 对该后端明确拒绝。`vla_server/tests` 和 `deployment/cloud/tests`：49 passed。版本、延迟、显存及复现命令见 [π₀.₅ 云端部署](../deployment/cloud/PI05.md)。

该成果是模型接口与在线推理兼容性证明。状态使用未归一化的诊断零值，D405 只占一条被标记有效的基础相机槽；没有真实 JetRover state/action 映射、后训练、RL Token 训练、机器人执行或闭环验证。原 SmolVLA 环境与驱动未改动。下文 Stage 1 与 SmolVLA 结论继续保留其原证据边界。

## 1. 2026-11-26 历史结论

**SmolVLA Stage 2：M1 已实测，M2/M3 已形成有边界的决策，M4 进入自身数据后训练准备。Stage 1：PASS_WITH_LIMITATIONS。** 已经通过真实观测→云端 GPU 推理→动作返回并记录的端到端实验，尚未通过 VLA 实际执行和反馈控制闭环。π₀.₅ Base 诊断部署已另行完成，两个模型都未建立可执行的 JetRover 本体映射。

```text
D405 真实 RGB + 六路舵机位置反馈 + Language
    → Research Observation → SSH / HTTP
    → AutoDL SmolVLA → Native Action [50,6]
    → JetRover 接收、校验、记录（已验证终点）
    ── 未启用执行 ──
    → Action Adapter → 任务/工作空间约束规划 → 真实控制 → 重新观测
```

| 模块 | 状态 | 证据边界 |
|---|---|---|
| 确定性机械臂运动 | PASS（历史） | 已审核 A→B→A；历史固定轨迹拔出10/10不是当前 VLA 成功率 |
| 六路连续反馈 | PASS（短时） | 约20 Hz 静态与动态读取；真实物理角度及内层事务关联未验证 |
| 故障恢复 | PASS_WITH_LIMITATIONS | 人工断电恢复通过；自动恢复 NOT_RUN，后来出现 READ_TIMEOUT |
| D405 | PASS | RGB/Depth/CameraInfo 已采集；深度单位、配准、外参尚未核实 |
| Real Observation | PASS_WITH_LIMITATIONS | 独立 Research Profile；正式可信输入校验未放宽 |
| SSH/HTTP + GPU 推理 | PASS | 52次真实实时请求成功，原生动作完整返回 |
| 模型状态/动作适配 | IN_PROGRESS（研究） | 名义本体契约已整理；训练物理语义及归一化待确认 |
| Action Adapter | IMPLEMENTED（合成路径） | 仅支持 synthetic_identity_v1；真实 native action 仍拒绝 |
| 工作空间研究 | RESEARCH BASELINE | 已有 URDF/FK、参数化场景、离散碰撞和规划；未认证实机安全 |
| 物理关节/夹爪、手眼、TCP 标定 | 手眼软件 IMPLEMENTED；物理标定 DEFERRED | 无真实采集样本或物理精度证明；其余物理标定未完成 |
| VLA 真机执行、约束规划集成、RJ45 任务实验 | NOT_RUN | 后续目标，不将真实推理称为物理闭环 |

## 2. 关键实验记录

Stage 1 实验客户端与服务端运行源码 `95621edcb758e653d42473958374802d8ab326e1`；反馈为冻结包 `73aafa9ecac071206f17afb095eb938e5a56a670`。最终文档提交 e77fa3d 并不是全部运行组件的版本。

| 指标 | 真实实验结果（2026-11-24） |
|---|---|
| 首批 / 连续实验 | 10/10 + 42/42 成功；连续段30.250 s，约1.388 Hz |
| 动作与身份 | 52份完整 50×6 有限值，两端请求 ID 逐一对应，未执行 |
| HTTP RTT | Mean 437.732 ms；P50 405.011 ms；P95 598.850 ms；Max 1235.501 ms |
| GPU forward | Mean 284.362 ms（CUDA同步计时） |
| Observation 构建拒绝 | 4+12次（等待有效图像/状态或图像过期）；不是HTTP失败 |
| 连续采集 | RGB 28.01 Hz、Depth 28.37 Hz、舵机轮询20.00 Hz、状态发布9.78 Hz |
| 人工恢复后反馈 | 30.014 s，600组六路，3600次有效外层应答，19.9979 Hz |
| 软件回归 | 去重378 passed / 1 skipped；研究 Schema 11 passed；云端4项ASGI边界断言 |

早期 R1-F1 静态600组/动态403组，分别3600/3600、2418/2418外层有效回复，动态 A→B→A 已经通过，不能再沿用旧交接中“动态未运行”的结论。之后曾出现 ID10 Status=-1；Stage 1 最后一次记录 ID1 READ_TIMEOUT，约101 ms无回复，采集 PAUSED、反馈无效、运动权限关闭。故障根因 UNKNOWN，不能断言由模型、网络或相机导致。当前实际小车状态未重新核验。

数据来源：[Stage 1 实验报告](real_operation/experiments/stage1_e2e_20261124/experiment_report.md)、[阶段总结](real_operation/STAGE1_DEVELOPMENT_SUMMARY.md)、[R1-F1 实验报告](real_operation/experiments/r1_f1_joint_20261124/experiment_report.md)。RTT 包含传输和服务处理，不等于纯网络延迟；推理成功率仅指已上传有效请求。

### 已有工作空间研究

`workspace_analysis/` 已实现 URDF/FK、工作空间采样、参数化 IDC 场景、全臂离散碰撞检查、任务可达性、标准 RRT-Connect、多起点、shortcut 与 RViz 回放。历史 T5.3-C 主试验90次中80次接受，10次 TIME_LIMIT；补充 Local-only 10/10。90条接受路径的标准 shortcut 中位关节路径长度下降7.399%、TCP长度下降27.460%，但31条间隙下降，额外处理时间中位82.807 s。8次准备运动属于参考起点到 ready，不是物理 Home 验证。结果说明需要进一步研究可行位姿与在线规划效率，不证明新算法创新或真实碰撞安全。

证据：[T5.3-C 历史实验](../workspace_analysis/docs/t5_3_c_robustness_shortcut.md)。不要在本轮模型语义审计中重写工作空间模块。

## 3. 2026-11-26 模型语义与归一化审计

### JetRover 名义本体

`[joint1,joint2,joint3,joint4,joint5,r_joint]` 对应舵机 `[1,2,3,4,5,10]`。五个机械臂关节加一个夹爪，非六自由度串联臂。厂商 YAML 配置五臂关节 init=500，夹爪 init=700，均 min=1000/max=0；现有转换 `q=(init-pulse)*240π/(180*1000)`。名义 rad 不代表独立物理标定，夹爪 rad 不是开口距离。SO-100 的肩/肘/腕/夹爪功能顺序存在候选对应，不能据此假定源模型训练通道单位及运动学完全一致。

### SmolVLA 实际 checkpoint 审计（2026-11-26）

- 实际 config: `observation.state [6]`、`action [6]`、`chunk_size=50`、`n_obs_steps=1`，STATE/ACTION 声明 MEAN_STD，VISUAL IDENTITY。
- 两个已导出的统计文件均仅含 `so100-blue.buffer.action`、`so100-red.buffer.action`、`so100.buffer.action` 的 mean/std。缺 `observation.state` 和无前缀 `action` 统计键。
- 固定 LeRobot 版本 `ff0acf5...` 的 `normalize_processor.py` 中，缺少特征统计键时会直接返回原 Tensor。项目现有官方 processor 调用没有显式选择统计组的逻辑；因此存在高置信的静默跳过风险。尚未独立复现实际 processor 运行状态，也没有证明历史52次每次都跳过。不要将该风险当成已经修复或实测确认的缺陷。
- 所有原生动作仍按 `native_0..5`、`model_native_unknown`、`semantics=unknown` 保留；50步和历史20ms offsets 不是已验证的物理控制时序。

专项分析（用户提供，已纳入仓库）：

- [JetRover 本体分析](model_adaptation/01_JetRover_Body_State_Action_Analysis.md)
- [SmolVLA 适配分析](model_adaptation/02_SmolVLA_JetRover_Adaptation_Analysis.md)

两份文件基于实际用户上传的 URDF/Xacro、厂商 servo_controller.yaml、云端 checkpoint 配置/统计输出与源码审计。本轮必须阅读，原始证据按需核对。

## 4. 2026-11-26 历史候选工作（当时等待正式 Instruction）

条件：AutoDL 无卡模式、约2 GB内存；JetRover 不在线；沿用 `feat/real-operation-pipeline`。最终具体执行范围由用户新 Instruction 决定。

1. SSH 登录 AutoDL，复用代理，同步分支，阅读上述三份入口和两份专项分析。核对模型/处理器实际版本与 checkpoint 文件，检查历史日志是否保存处理前后 Tensor。
2. 核验归一化：源码和 NumPy 轻量数值验证优先；内存允许才独立测试官方 processor，不加载完整模型。若不能运行，明确 NOT_RUN。不能任选一组 SO-100 统计或用动作统计填补状态统计。
3. 研究预训练数据、源机器人驱动与数据集 metadata，确定通道、单位、绝对/增量、零位、方向、夹爪、归一化及频率。若有可靠契约，设计显式 State/Action Adapter 并 CPU 离线测试；无证据则保留 UNKNOWN，不注册真实执行映射。
4. 复用历史真实 Observation/动作记录做离线接口和回归验证；历史动作只能用于研究检查，不能冒充正确控制标签。若直接迁移不可证实，准备 JetRover 数据采集和后训练方案，不提前训练。
5. 记录本轮实现、证据、测试和未完成项。保持原正式协议及执行保护；提交推送到指定分支。更新 STATUS 及相关专项文档。

**不做：** 完整模型推理、GPU租用、实机动作、串口/相机驱动修改、物理标定、重新设计通信、工作空间算法扩展、无证据的模型参数修改。不为了文档整理而重构源码或迁移部署目录。

## 5. 后续路线（不是本轮授权）

先解决训练语义与本体映射可行性；有 GPU 后使用已记录的真实 Observation 回放，核对实际 processors 与新旧推理输出。若 base 不能可靠迁移，采集 JetRover 自身的图像、真实状态、实际示教目标动作和时间，建立数据集并微调；state 与 action 分别记录。实机可用后验证故障恢复、关节/夹爪标定及可信时间关联；按任务需求完成手眼和 TCP；经过离线、仿真及受控执行验证，再建立真实反馈闭环并集成论文两项核心算法。未明确语义前禁止连接 VLA 输出到控制器。

## 6. 代码导航

| 路径（仓库根目录相对） | 职责 |
|---|---|
| `patches/jetrover_readback/` | 唯一串口、有界读回、持续反馈、故障隔离 |
| `cable_robot_control/` | 传统控制与经审核的运动执行接口 |
| `camera/ros2/d405_bringup/` | D405 launch 包装 |
| `cable_robot_vla/cable_robot_vla/hardware_feedback.py` / `robot_state_provider.py` | 反馈证据和名义关节转换 |
| `cable_robot_vla/cable_robot_vla/real_camera.py` / `real_observation_node.py` | 感知及 Observation 基础 |
| `vla_protocol/src/vla_protocol/research.py` / `action.py` | 独立研究观测与动作协议 |
| `vla_server/src/vla_server/observation_adapter.py` | 模型特征绑定，非训练语义证明 |
| `vla_server/src/vla_server/policies/smolvla.py` | 官方模型、pre/postprocess、native action |
| `cable_robot_vla/cable_robot_vla/policy_client.py` / `action_adapter.py` | HTTP 客户端、显式映射注册框架（真实动作未启用） |
| `deployment/local/stage1_inspection.py` / `replay_stage1_inspection.py` / `analyze_stage1_inspection.py` | 真实推理、明确回放、分析 |
| `workspace_analysis/` | 工作空间、可达性、碰撞和规划研究 |

## 7. 文档目录与维护约定

本节组织方案已完成入口与专项文档落库；仅归档两份早期 Git 快照，其余历史计划按用途索引并保留路径。2026-11-26 的远端树已核实：`docs/real_operation/` 含使用说明、设计、诊断、实验、证据；`workspace_analysis/docs/` 和 `deployment/` 含模块专属资料。先建立三份入口和专项目录，不必移动全部文件才开始开发。

```text
docs/
├── PROJECT_CONTEXT.md
├── DEVELOPMENT_ENVIRONMENT.md
├── DEVELOPMENT_STATUS.md
├── model_adaptation/
│   ├── 01_JetRover_Body_State_Action_Analysis.md
│   └── 02_SmolVLA_JetRover_Adaptation_Analysis.md
├── real_operation/
│   ├── STAGE1_USER_GUIDE.md
│   ├── STAGE1_DEVELOPMENT_SUMMARY.md
│   ├── [现有设计/验收/维护文档]
│   ├── evidence/              # 保留原路径和原始证据
│   └── experiments/           # 保留实验目录、图片、JSON、CSV
└── archive/                   # 可选：经核验已过时的历史计划/交接
workspace_analysis/docs/        # 模块自己的科研资料，不强制搬迁
deployment/cloud/              # 模块自己的部署资料
deployment/local/
```

### 当前资料导航（原路径）

| 用途 | 阅读入口 |
|---|---|
| 系统启动与数据格式 | [STAGE1_USER_GUIDE](real_operation/STAGE1_USER_GUIDE.md) |
| 最新真实实验总结 | [STAGE1_DEVELOPMENT_SUMMARY](real_operation/STAGE1_DEVELOPMENT_SUMMARY.md) |
| 验收与当前边界 | [R1_R2_ACCEPTANCE](real_operation/R1_R2_ACCEPTANCE.md)、[END_TO_END_INTEGRATION](real_operation/END_TO_END_INTEGRATION.md) |
| 早期动作空间审计 | [ACTION_CALIBRATION](real_operation/ACTION_CALIBRATION.md)（历史，最新专项分析优先） |
| 硬件故障与维护 | [JETROVER_R1_TECHNICAL_REFERENCES](real_operation/JETROVER_R1_TECHNICAL_REFERENCES.md)、[R1_SDK_MAINTENANCE_PLAN](real_operation/R1_SDK_MAINTENANCE_PLAN.md)、[USB_CDC_DIAGNOSIS_AND_RECOVERY](real_operation/USB_CDC_DIAGNOSIS_AND_RECOVERY.md) |
| 历史云部署与仿真 | [STAGE2](../deployment/cloud/STAGE2.md)、[STAGE23](../deployment/local/STAGE23.md)（这里的历史 Stage 编号不等于当前总体阶段） |
| 原始实验 | [Stage 1](real_operation/experiments/stage1_e2e_20261124/experiment_report.md)、[R1-F1](real_operation/experiments/r1_f1_joint_20261124/experiment_report.md) |

### 整理规则

- 入口文件仅保留3份，避免新的总览、handoff、progress 在根目录反复堆叠。专项结论更新原文或增加日期清楚的版本；历史实验不覆盖。
- 先 `git ls-files docs workspace_analysis/docs deployment`，按“有效操作/设计、专项分析、实验与原始证据、已被取代的历史计划”分类。对于 `R1_*_PLAN`、`R1_*_PROGRESS`、`git_status_before_*` 等先判断是否仍被现行文档引用；只有确认过时的才考虑归档。`R1_SDK_MAINTENANCE_PLAN.md` 等仍有效的操作文档不能因名称含 PLAN 就归档。
- 如用户批准实际迁移，单独使用 `git mv` 做文档整理提交，更新所有 Markdown 相对链接、README、代码/脚本里的文件引用及索引；检查链接并保留必要兼容入口。不要删除旧证据或改写已提交实验数据/版本标记；已发布的固定 SHA 链接保持有效。若路径影响运行或数据追溯，先保留原路径，仅索引分类。
- 专项分析文件统一保留上面带 01/02 的原始文件名，避免其内部交叉链接失效；如采用用户截图中的无编号命名，需同时改相对链接和索引，不留重复副本。
- 敏感原始配置、个人任务书、完整模型权重和大型实验原始文件不默认入库；仅提交必要的脱敏材料、分析结果与可追溯引用。
- 每轮结束更新本文件的基线、状态、指标、问题和下一步；环境变化更新 ENVIRONMENT，研究范围变化更新 CONTEXT。新聊天先读三份入口，再按任务读取对应专项资料，不需要遍历全部历史文档。

## 8. 2026-11-26 上下文对齐与目录审计

本轮仅文档整理；第4节及专项文档中的开发步骤是后续候选任务，不构成本轮开发授权。未加载模型、运行推理、连接机器人或修改算法。

同步前服务器为干净 detached HEAD `95621ed`；经既有 Mihomo 成功 fetch，检出同名跟踪分支 `feat/real-operation-pipeline`，同步基线 `e77fa3d1cc18f3ead5a6b94438054e8048271436`。本地此前无该分支，本次只建立该原远端分支的本地跟踪，不另起功能分支。

### 分类与保留决定

|类别|路径与决定|
|---|---|
|长期研究/开发入口|本目录三份入口；architecture.md、vla_integration.md、jetrover_vendor_api.md 保留|
|专项技术分析|model_adaptation/ 两份编号分析；real_operation/ACTION_CALIBRATION.md 为早期审计，最新专项结论优先|
|运行维护与接口设计|real_operation/ 的 USER_GUIDE、CAMERA_AND_JOINT_STATE、SERVO_READBACK_DESIGN、HARDWARE_INTERFACE_AUDIT、技术参考、USB诊断及 R1_SDK_MAINTENANCE_PLAN 保留原路径|
|阶段总结与历史验收|STAGE1_DEVELOPMENT_SUMMARY、R1_R2_ACCEPTANCE、END_TO_END_INTEGRATION、TEST_RESULTS、PHASE2、CONTINUOUS_FEEDBACK_EXPERIMENT 与根目录 stage15*/vla_stage1_verification 保留；旧状态以最新 Stage 1 证据为准|
|历史计划与执行过程|R1_OWNER_STAGE_A_PLAN、R1_D2_D4_EXECUTION_PLAN、R1_D2_D4_PROGRESS、R1_*RESULT*、CONTINUOUS_MOTION_REVIEW 保留；包含已执行结果、安全边界或被现行文档引用，避免仅按文件名移动|
|历史 Git 快照|两份 git_status_before_* 经 git mv 迁至 archive/git_snapshots/；内容原样保留|
|实验与原始证据|real_operation/evidence/、experiments/ 全部原样保留|
|模块资料|workspace_analysis/docs/、deployment/cloud/、deployment/local/ 保持原路径|

归档快照：[轨迹工作前](archive/git_snapshots/git_status_before_insert_pullout.md)、[topic读回前](archive/git_snapshots/git_status_before_topic_readback.md)。

当前阻塞仍为反馈故障恢复、物理标定/时间关联、模型训练契约及归一化有效性。运行 processor 探针、源数据研究和映射开发均等待正式 Instruction。

核验补充：以标准库只读解析服务器两个 processor safetensors 文件头，均仅有三组 SO-100 action mean/std，确认缺 observation.state 与无前缀 action 键；没有运行 processor，实际转换行为仍 NOT_RUN。新增五份文档33个本地链接目标均存在；两份归档快照无旧完整路径引用。git diff --check 用于提交前格式检查；本次未运行代码测试。

## 9. Stage 2 本轮结果（2026-11-26）

工作基线 `abf447e8198f1ae2576049a177027f4e94f43604`，沿用原分支。本节记录当时进展；第4节与专项分析第7节的待执行清单作为历史候选保留。当前优先级以文首 2026-12-07 路线为准。

- M1 COMPLETE：固定官方 normalization step 和完整 pre/postprocessor（CPU device override）运行成功，未加载模型。state零/非零/历史输入、action零/非零及完整链路检查均原样返回；两个隔离正控制变换断言通过。10项结构化检查。三组统计被加载但不匹配标准特征键，实际未使用。峰值RSS约744MiB。
- 受管checkpoint哈希与原receipt完全相同，inventory `340a52a2b92f41fc9b8410bed0cd93743543bdb276e36125a74b73e0446add28`；原server配置只override device，无dataset_stats。52条历史diagnostics缺中间Tensor，不能逐次实证旧变换。Stage 1链路结论不变，动作物理语义仍unknown。
- M2 COMPLETE_WITH_UNKNOWNS：固定模型卡、论文、参考数据v2.1/v3.0 metadata、固定SO驱动与迁移issue完成一轮定向调查。六维参考顺序与30FPS确认；source训练单位、零位、方向、完整state统计、三组选组与精确动作时序未恢复。停止扩大溯源，不下载旧权重或大数据集。
- M3 COMPLETE：功能对应可行；sign/offset、夹爪映射需实测，运动学与腕部视角差异不由单位转换解决。直接映射未达到开发条件，复杂IK重定向本轮不开发。
- M4 ROUTE_B_OFFLINE_READY：主推荐JetRover数据后训练，保留直接映射为有条件的研究基线。已实现独立六维state/action staging契约、流式训练集统计与校验器；6项单元测试含多种拒绝子例通过。严格区分真实反馈与实际下发目标；合成数据不计作真实示教。LeRobot转换器/视频解码检查、真实数据采集、训练与闭环NOT_RUN。

实现：[processor探针](../deployment/cloud/scripts/probe_processors.py)、[Dataset校验器](../deployment/local/validate_adaptation_dataset.py)、[测试](../deployment/local/tests/test_adaptation_dataset.py)。证据：[数值](model_adaptation/results/stage2_20261126/processor_probe.json)、[运行配置/receipt](model_adaptation/results/stage2_20261126/runtime_audit.json)、[数据metadata](model_adaptation/results/stage2_20261126/source_metadata.json)、[离线测试](model_adaptation/results/stage2_20261126/dataset_tests.txt)。

路线论证、训练契约表、数据格式及采集/转换/pilot/正式训练方案统一维护于[专项分析第9–10节](model_adaptation/02_SmolVLA_JetRover_Adaptation_Analysis.md)。没有修改推理部署、官方统计、驱动、协议、工作空间算法或执行保护。

### 下一轮

先复用本轮结果，不重做Stage 1。实机可用后先验证人工恢复边界与反馈稳定性、逐关节/夹爪标定、原始时间关联；冻结数据契约、采样周期和容差，再受监督示教。GPU可用后先完成LeRobot转换与视频round-trip、独立split/统计核对、实际processor归一化正控制，然后小规模pilot训练与冻结测试。依学习曲线扩展数据；真实执行另经受控验证。不得用旧native action充当正确目标标签。
