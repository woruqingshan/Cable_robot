# VLA 真机保护机制核对表

当前版本见 [V15.3](#v153-起点复核与独立预热)。以下 V15.1、V15.2 内容用于解释历史日志。

适用范围为代码 387660a 的 1208、严格 H3、E/E、hold 路径。此文档未改变任何运行条件。数值来自当时的生效参数和源码，并非对下一次现场运动的授权。设备配置与 URDF 决定物理限位，其他数值属于工程策略。

## 先定位停止阶段

检查对应运行目录的 summary.json 和 obsNN/result.json。cycle、substep 从 1 开始，obs00 对应第 1 轮。以 stepNN/motion.jsonl 中的 sent 核对发令，以子步 result.json 核对完成，以 full_chunk 核对完整三步轮次。done 可能包含未完整执行的轮次。

| 日志标记 | 判据及来源 | 影响 |
|---|---|---|
| capture unavailable、inference identity | [demo.py](../deployment/local/e6/demo.py) 等待采集 20 s。[loop.py](../deployment/local/e6/loop.py) HTTP 连接超时参数 130 s，校验请求、双图摘要、Pulse、FK、模型、开关、参考、指令、种子、噪声、版本及有限 10×7 数组 | 输入或返回不匹配时不采用动作 |
| expired chunk | demo.guard 按本组观测的接收时间计算，须小于 15 s，包含推理与前序子步耗时 | 网络调用成功也可能过期 |
| stale feedback、stale start、feedback gap | [phase15_feedback.py](../deployment/local/phase15_feedback.py) 校验原始帧、状态、序号和发布者。驱动状态和原始组时效 500 ms。 [jet_manual.py](../deployment/local/jet_manual.py) 三组起点各轴极差 ≤5 Pulse，取点时最新帧年龄 <300 ms，发令时 ≤300 ms，运动中间隔 ≤500 ms | 拒绝过期起点，运动中异常请求停臂 |
| unexpected change during planning、planning anchor changed twice | [strict_h3.prepare](../deployment/local/e6/strict_h3.py) 规划期间新反馈与前一实测点、规划起点分别比较，六路最大差 ≤3 Pulse。提交计划时前五轴必须与审核点逐项一致。允许一次未发令重算 | 即使变化仅 1 Pulse 也可能触发重算。第二次仍不同则停。对照 input.json 与 replan/input.json，后者不能证明第二次变化的数值 |
| IK rejected、quantized pose residual | 原请求和量化后位移 ≤100 mm、旋转 ≤5°。求解器须接受，量化后残差 ≤5 mm、≤0.10 rad。[phase1_trajectory.py](../deployment/local/phase1_trajectory.py) | 此处 5 mm 是误差上限，与底盘余量方向相反 |
| outside reviewed workspace、base plane | 初始 FK 各轴 ±300 mm 与本批现场框求交。V15 现场框 X [−60,180]、Y [−80,80]、Z [180,450] mm。逐 Pulse 名义插值和反馈检查关节及 XYZ，另查基座平面 | 末端在框内不能证明整臂净空。State 半宽 0.1 m 不参与碰撞判定 |
| current chassis、chassis envelope、feedback near chassis | [Chassis.review](../deployment/local/e6/clearance.py) 对 link2、link3、link4、servo_link2、link5 与黑绿后壳和雷达计算名义分离下界，严格大于 5 mm | 分别对应起点、候选路径和运动中反馈。发生在发令前还是发令后需查 sent |
| BUSY、external command、missing echo or forwarding | 运行锁和手动锁、1208 所有权、控制进程、ROS 发布订阅拓扑、指令回显与转发。发令后 500 ms 内检查确认 | 回显及转发不能证明总线已执行，仍需位置反馈 |
| reverse motion、unexpected excursion、outside joint path | [raw_decision](../deployment/local/phase16g4_supervision.py) 与 jet_manual.move 检查反向 >3 Pulse、超出起终点区间 >5 Pulse、夹爪漂移 >3 Pulse、关节向量相对规划线段投影最大偏差 >12 Pulse | 保持轴单次偏移 >3 Pulse 会监视，同向连续偏移、多轴关联异常或越界可停臂 |
| motion end uncertain、large tracking error、no response | 时长至少 2 s，按最大关节变化和 22 Pulse/s 向上取整至 0.125 s，最长 30 s。指令时长后 0.3 s 起取 5 组，极差 ≤5 Pulse，终点残差 ≤12 Pulse。请求 ≥10 Pulse 的轴需沿目标方向至少移动 3 Pulse | 不要求精确等于目标。运动确认窗口止于指令时长加 1.5 s |

## 几何保护及独立转场

5 mm 是 V13 引入的工程余量，并非实测距离。看 start_clearance.json、clearance.json 和 distance.jsonl 的 limiting_bound，核对同一姿态下的 link、part、pulse、bound_mm。不能将尚未执行的候选与当前夹爪到车体的目测高度直接比较。视觉网格和离散路径不覆盖全部装配偏差、外部物体、线缆及刹停距离。

严格模式仅在未发令原路径因 link2 与黑色后壳受限且 J2 变化时尝试同目标备选 IK，仍执行路径审核。原解与备选分开存档，重算时先看 plan.json 的 review_folder。[recover-b](../deployment/local/e6/recover.py) 单独检查返回路径和反馈，不自动回位。

## 停止和验收

车端个人 YAML 的 reobserve 和 observe_only 在严格模式被覆盖为 stop。observe_only 表示几何锁定后只推理，不能继续发令。暂停不是急停，暂停超时 120 s。终端 STOP 或独立终端 ~/jet vla stop 请求停止，网络等待可延迟处理，不能保证停距。需现场监督并可立即断电。

严格验收只认同一批次 30 个完整 H3、90 次发令与 90 个确认完成动作，无部分、拒绝、只读或异常。历史静态双窗口和 I7 关节窗口不属于本流程。

## V15.2 可选无屏机箱

选择与实物一致的后部组件。默认 stock 采用完整带屏模型。仅在确认未安装斜立屏幕组件时，在每次 config、preview、run 或单独的 recover-b 命令中加入 `--chassis-profile no-screen`。该选项不持久化，重启后仍按每次命令选择。使用原有 exploration 模式及已配置的底盘余量。重新装屏后恢复 stock。无须修改厂商 URDF、ROS 驱动、服务或模型，也不更改 E/E 和 H3。

黑色外观 STL 合并了多个零件。对已识别的三角面序列，面号从零开始，前 5533 个面属于机箱、平顶和底部支架，最后 1813 个面构成独立的斜屏组件。使用原始顶点顺序和内容摘要匹配，拒绝对未知版本套用索引。绿色底座与雷达均保留。原有起点、路径、反馈和转场审核共用所选模型。实际线缆和加装零件不在该模型的验证范围内。

config 只展示请求。preview 加上与正式批次相同的配置参数可在不发令的情况下加载实际模型。核对 Loaded chassis、chassis.json 和 summary.json，确认 chassis_profile 为 no-screen，back_shell_black_link 有 5533 个三角面。metadata.json 记录请求的配置。命令缺少该参数时不会继承上一次的选择。若顶点摘要不匹配，核实 ROS 当前加载的描述包和硬件版本。启动与 STOP 操作参见原运行说明。

2026-12-30 在 960890c 基础上进行 CPU 验证。使用本地视觉 STL、替代 FK 后端和模拟采集及驱动，验证带屏和无屏切换、保留机箱、拒绝未知网格、严格 H3 统计。单元测试可设置 JET_BLACK_SHELL_STL 指向 back_shell_black_link.stl 后运行 deployment.local.e6.test_chassis_profile。未启动真机或云端，未标定实车安装偏差。

### 2026-12-30 无屏车实测

本机后续 config、preview、recover-b、run 都显式加 `--chassis-profile no-screen`。车端 ebd70ee，常驻云端 387660a，协议 12，未重启。加载黑壳 5533 面，顶部 86.328 mm，绿色底座 7205 面，雷达 2300 面。V15 主批和 B1 原候选使用实测起点重新求解，原目标一致，路径下界均为 8.981 mm，未用备选，未向硬件发送历史动作。此复算不代表已验证真实间隙。

B 转场单列。严格 H3、True、seed 7、固定参考、E/E 原尺度、hold、V15 现场框。正式推理 1 次，策略 161.6 ms，RTT 1.972 s。完成 1 个子步，0 个完整 H3。首步反馈 FK 位移约 [−5.60,−0.54,−2.05] mm。第 2 步初次规划和重算间 J1 从 503 变为 502 Pulse，两条路径下界均为 8.998 mm。重算后前五轴再次未逐项匹配，strict_h3.prepare 报 planning anchor changed twice，未发令，末次不一致的轴和数值未存。未自动补跑或回位。仅 1 组正式双图，无下一轮观测。后续先补齐规划起点变更记录，不能据此断定纯噪声或机械故障。

## V15.3 起点复核与独立预热

2026-12-30，基于 fbea59b 的车端更新。V15.2 允许规划期间有小幅变化，却在第二次起点不匹配时直接停止。现在每个未发令子步单独维护已通过审核的五轴起点与计划。若反馈回到本步已审核起点，直接选它对应的计划。新起点完整重算。起点同时对照上一步实测值、本步首个起点和当前规划起点，沿用 max_start_delta_pulse，防止逐次小幅偏移累积。夹爪 hold 采用最新反馈。审核失败、观测过期或反馈异常仍停。不会跨动作复用，发令后没有重试。单独调用 recover-b 时也按最新起点审核，使用独立转场期限。

每步 anchors.jsonl 保存初始三组、后续采样、反馈序号、时间、各轴偏差、选中目录和异常。按 plan.json 的 review_folder 查看本步目录或 replan、replan2 等子目录。实际发令仍检查原有起点时效和观测期限。tracking_mm 和 tracking_deg 对比量化目标 FK 与结束反馈 FK，只作统计。remaining_at_send_s 按发令回调时刻记录。几何 bound_mm 只表示模型分离下界。

严格 H3 的 run 自动执行一次独立预热。warmup/ 的双图和反馈单独推理，独立云端运行标识，不进入动作适配、发令或正式计数。预热成功后重新采集 obs00。云端协议 12 不变。summary.json 单列 warmup_decisions，strict_h3_pass 按正整数 N 验收 N 个完整 H3 和 3N 个完成步，strict_h3_30_pass 专指 N=30。保留所有失败状态，不合并运行。

软件验证使用 Python 模拟传感器、云端和执行器，覆盖 5 轮和 30 轮、预热失败、第二步几何拒绝、起点往返、漂移、过期及 STOP。Linux 项目根目录可运行 `PYTHONPATH=workspace_analysis/src python3 -m unittest deployment.local.e6.test_strict_h3 deployment.local.e6.test_h3_session`。无新增依赖或启动服务。真实双图、GPU、驱动及运动待现场验收。

### 现场执行

操作员充电开机后先手动执行 `~/jet start` 到 B，代理从 `~/jet status` 开始。已就绪不重复启动或转场。核对主仓库、运行副本、~/jet 入口和实际加载文件。确认双图、1208 唯一控制权及反馈、SSH 隧道和常驻模型。兼容的已运行云服务无需重启。沿用已确认的硬件和场地配置，用相同参数先运行 config 再运行 run。无屏设备显式加 `--chassis-profile no-screen`，保留 5 mm 余量、固定参考、E/E 原尺度和 hold。配置与现场变化时先核对。STOP 和断电按原手册，停止后不自动复位。回退只在静止且无运行时将车端恢复到此前验证版本，未改变个人 YAML、模型或驱动。
