# Phase 1.4 · 三维动作覆盖与真实反馈验证 · 2026-12-17

**物理验证 BLOCKED，软件回归 PASS。** A 有 4 条轨迹发过位置命令，0 条完成十步。C、D 只做离线对照，实体 NOT_RUN。未达到 FREE_SPACE_RETARGETING_BASELINE_VALIDATED 或 IDC_CONSTRAINED_TASK_VALIDATED。未运行 B、E、模型服务或夹爪、底盘、接触控制。

## 现场与证据

JetRover / Jetson Orin NX，Humble。GitHub 与车端起始 HEAD 均为 f129d52a94fc0965a472427bdb671f5a9fcabcbe，分支 feat/real-operation-pipeline，初始工作区干净。实验运行于该基线上的工作树。实际运动时的源码哈希在 [runs.json](experiments/phase14_20261217/runs.json)，包含两版批处理入口。收尾的防护、日志、图表及回归更新见 [closeout.json](experiments/phase14_20261217/closeout.json)，没有用收尾版重新驱动机械臂。

- RRC 由 start_app_node.service 内 PID 4113 独占，/dev/rrc → /dev/ttyACM0。入口 /home/ubuntu/ros2_ws/install/ros_robot_controller/lib/ros_robot_controller/ros_robot_controller，进程 PYTHONPATH 解析和原厂节点、SDK 文件哈希通过 owner 检查。控制进程 PID 4139，原厂 servo_controller 来自 ~/ros2_ws/build/servo_controller/servo_controller。
- ArmInterface → /servo_controller → controller_manager → ServoManager → bus_servo/set_position。以 get_state 的六路 SDK 读数为反馈。控制器缓存只作旁证。13 条位置指令均有一致的转发记录。软件停止走 bus_servo/set_state，已核对订阅和 stop 处理代码，3 次发起停止，另一次在段间直接停止调度。没有硬件停止应答证据。现场物理断电独立保留。
- 厂商 URDF 展开哈希 47f65164…，配置 d0b7ad3e…，现场复读设备范围均 0–1000。joint1…5 采用 q=(500−P)π/750 rad，URDF ±2.09 rad 与取整往返联合限制为 2–998。初始 [496,764,15,221,501,505]，五轴减/增余量分别 494/502、762/234、13/983、219/777、499/497 Pulse。ID10 只读。名义 end_effector_link 作为 TCP，PHYSICAL_TCP_UNMEASURED。纸面没有提供独立标定位移。未通过全臂碰撞验收。
- 本次所有人工任务均为 SYNTHETIC_TASKSPACE_TEST。POSITION_ONLY_RELAXED 是位置消融。未产生或重放 REAL_VLA_ACTION。base_link 平移，基座旋转左乘、工具旋转右乘。固定每条起点构造十个参考，复用 ReferencePoseIK、ArmMap 和 review_path，按最大脉冲差逐 Pulse 采样检查，未验证采样间连续碰撞。位置 ≤5 mm，完整姿态另需 ≤0.10 rad。位置消融仍检查相对计划姿态的偏差。关节跟踪逐轴 ≤4 Pulse。
- 每批计划绑定哈希、身份、时间和现场空间。每条从新鲜实测值重新求解，超出已审轨迹 4 Pulse、5 mm 或 0.10 rad 拒绝。段间更新实际起点和时长，固定本条参考。最低 0.8 s/段，按 22 Pulse/s 控制速度，无额外 22 Pulse 行程限制。反馈时效、反向、偏离、静止性、转发、STOP 与超时沿用监督执行器。原始实验目录在车端 ~/zsy_projects/data/experiments/phase14_20261217_Iy7gM5/。

## 原厂反馈诊断

|无运动命令窗口|有效/请求|中位/P95/最大 ms|超时|相邻跳变 >3 Pulse|
|---|---:|---:|---:|---|
|[初始 60.05 s](experiments/phase14_20261217/health.json)|567/567|25.09/30.05/36.62|0|J1 7 次，最大 7|
|[复核 60.05 s](experiments/phase14_20261217/health2.json)|565/565|24.41/30.27/212.44|0|无|
|[暂停后 60.03 s](experiments/phase14_20261217/health3.json)|564/564|24.96/30.86/127.07|0|J4 6 次，最大 5|

初版只按完整性、时效和短期稳定性准入，未统计长窗口跳变。前三次实体尝试后回查初始窗口，发现其不满足后加的跳变准入条件。第二窗口首次启动因 DDS 尚未发现 controller_manager 拒绝，现场核对后改为最多等待 5 秒发现，保持原订阅检查。第二窗口合格后只再执行一次 −Y。第三窗口复现 J4 跳变并阻断后续运动。三窗口 IMU 和电池都有数据。原厂 SDK 的队列阻塞读取没有内部期限，响应解包后没有比对请求 ID/命令。0.45 s 客户端期限不能解除驱动内部阻塞。没有证据证明本次发生串包、USB 掉线或真实反向机械运动。禁止通过平滑替换原始反馈或放宽门限取得通过。

## A · 方向覆盖

[初始构型](experiments/phase14_20261217/static.json)和[历史构型](experiments/phase14_20261217/historical.json)复现前次本机 HTML 汇总。此前试验用临时脚本，本轮已固化为 suite。历史构型取 [Phase 1.2 A 末态](PHASE12_TRAJECTORY_TRACKING_20261215.md)，没有发送历史关节值。

|起点|20 mm 仅位置 / 保姿|30 mm 仅位置 / 保姿|
|---|---|---|
|初始|25/26 · 5/26|22/26 · 5/26|
|历史外伸|26/26 · 14/26|26/26 · 10/26|
|[暂停后](experiments/phase14_20261217/afterA.json)|25/26 · 5/26|未重复|

初始 20 mm 仅位置除 −Z 9/10 外五轴向均 10/10。保姿 ±X、+Z 为 10，±Y 为 4，−Z 为 3。−Z 因 Pulse 量化回转超出名义限位，±Y 保姿超过位置容差。斜向、30 mm 均只做离线检查。

![26 方向通过情况](experiments/phase14_20261217/directions.png)

### 真实运动

下表使用每条最后一个**已验收**的稳定样本。比例相对该步累计参考。时间为首发至最后跟踪读数，含失败步。未完成整条的最后读数不作终点验收。

|批次及目标|下发/验收|有效位移 / 累计目标|方向偏差|侧偏|完成比例|时间 s|
|---|---:|---|---:|---:|---:|---:|
|A +Z 保姿 20 mm|2/1|0 / 2 mm|未定义|0|0%|2.60|
|Ax +Y 仅位置 20 mm|5/5|7.87 / 10 mm|3.62°|0.50 mm|78.7%|7.19|
|Az +X 保姿 20 mm|1/0|无稳定验收|—|—|—|0.25|
|A4 −Y 仅位置 10 mm|5/4|1.75 / 4 mm|38.85°|1.41 mm|43.8%|6.94|

- +Z 第 2 步 J3 起点 13、目标 23、反馈 15，触发主关节进度不足。累计期望 +4 mm，量化 FK +4.14 mm，反馈 FK −2.76 mm。第 1 步零位移仍在容差内，显示小步验收需结合累计进度。
- +Y 第 5 步量化 FK 沿目标 9.62 mm，反馈 7.87 mm，绕基座 Z 约 +4.32°。随后 J1 从 514 跳至 518，段间漂移中断。相对全程只完成 39.4%。Ay 更换顺序的预览因超出原审范围主动撤销，零发送。
- +X 第 1 步 J1 从 514 目标 513，读到 518，触发反向保护。−Y 第 5 步未命令的 J4 从 219 读到 213，越出该段允许范围。两次均有 stop_requested。未做固定补偿或自动回位。−X、−Z、斜向和更长轨迹没有实体数据。
- 四条起始候选 OFFLINE_IK_PASS。PHYSICAL_EXECUTION_COMPLETE 为 0/4，整条 JOINT_TRACKING_PASS、NOMINAL_TASKSPACE_PASS 均未取得。分母只含发过指令的轨迹。轨迹图末点含保护前的最后瞬时样本，不能当作稳定终点。

![目标、取整和回读 FK](experiments/phase14_20261217/tracking.png)

## C · 固定位置旋转

[初始旋转矩阵及残差](experiments/phase14_20261217/static_C_detail.json)和[暂停后对照](experiments/phase14_20261217/afterA_C_detail.json)。连续通过步数，斜线表示初始与暂停后不同。没有实体旋转验收。

|轴|−10°|−5°|+5°|+10°|
|---|---:|---:|---:|---:|
|基座 X|8/7|10|10|8/7|
|基座 Y|3|6|10|10|
|基座 Z|4|9|9|4|
|工具 Z|10|10|10|10|

基座 Y 负向触及关节量化限位，X、Z 未通过的候选超过位置容差。工具 Z +10° 在初始构型的名义位置漂移接近零，姿态残差 0.16°。5° 指令小于姿态容差，需另查实际旋转向量。

![旋转前缀](experiments/phase14_20261217/rotation.png)

## D · 同一起点 +Y 20 mm 与基座 Z 旋转

[初始](experiments/phase14_20261217/static_D_detail.json)和[暂停后](experiments/phase14_20261217/afterA_D_detail.json)各自从同一状态对照，完整姿态约束。表中百分比为十步前缀占比，不能解释成重复试验的成功概率。

|旋转|两构型连续通过|初始首次失败或末点|暂停后首次失败或末点|
|---|---:|---|---|
|−10°|2|第 3 步 6.65 mm|第 3 步 6.56 mm|
|0°|4|第 5 步 5.83 mm|第 5 步 5.75 mm|
|+5°|7|第 8 步 5.07 mm|第 8 步取整前 4.989，取整后 5.032 mm|
|+10°|10|末点 1.08 mm / 0.29°|末点 1.04 mm / 0.28°|

![平移旋转组合](experiments/phase14_20261217/coupling.png)

当前求解器能区分旋转要求对同一平移的影响。五轴最多独立控制五个速度分量，但具体 IK 拒绝不能据此证明几何不可达。物理耦合尚未验证。下一步先核验无命令时的读数和机械静止性，必要时经现场单独批准，在同一 RRC 所有者内使用带 ID、命令匹配和时间戳的增强回读做对照。不要自动重启整车。再测试工具轴与基座旋转、D +10°，补齐 A。后续可比较量化邻域候选和阶段性任务姿态约束，保留原始动作及固定全局参考，不用位置消融替代完整 VLA 结果。当前不具备在线自动控制验收条件。

## 复现与收尾

- 复用现有 Humble、原厂 ros2_ws underlay、项目 Python 路径与 runtime/python，详见 [环境](../DEVELOPMENT_ENVIRONMENT.md)。不需 colcon、AutoDL、代理改动或服务切换。原厂开机服务保持 active，增强单元 inactive。收尾六路 [503,761,15,216,501,505]，J3 向减小仅 13 Pulse。重启后重新核对驱动、串口、厂商限位、环境、最新静态窗口和现场空间，不复用此记录。
- 在仓库根目录执行 `python3 -m pytest -q deployment/local/tests/test_phase1*.py`，57 项通过。运行 `python3 -m deployment.local.phase14_static DATA/health.json` 做静态读取，使用新的数据目录，另备现场实读 limits.json。健康文件名 health*.json，按修改时间选最新一份。最终版回放三窗口在各自结束时依次拒绝、通过、拒绝。15 分钟内仍须结合最近故障和现场状态审核。
- `phase14_taskspace.request` 构造参数，批次 JSON 包含 kind=taskspace、rate、region 和 cases 数组。各次实测请求见 runs.json，方向归一化，mm 指总长度，deg 指总角度。使用 `python3 -m deployment.local.phase1_batch --data DATA --request REQUEST --out NEW_DRY` 生成计划。只有重新核验并获现场批准后才能在同入口用 --review 指定新 plan.json，输出到独立目录并交互确认 SHA。Ctrl+C 或 DATA/STOP 取消，实体断电独立于软件。新批次不得删除旧 STOP 继续原计划。
- `python3 -m deployment.local.plot_phase14 RAW OUT` 从原始目录导出。runs.json 中 reads 为主机请求起止单调纳秒加六路 Pulse，samples 为接收单调纳秒加六路 Pulse，published_ns 是主机墙钟纳秒。计划路径、实际发出的通道、完整反馈、每步名义 FK、残差和失败原因分开保存。历史批次原始文件保留车端，仓库只交付实验数据与图表。

## 同日追加 · 原厂主动查询与增强只读对照

现场另行批准只读切换。以下状态更新前文的收尾快照。没有继续驱动机械臂。见[数据、原始回包片段、脚本与文件哈希](experiments/phase14_20261217/feedback_comparison.json)。

**两个接口。** 原厂 get_state 可以连续轮询真实位置，每次请求串行读取 1–5、10。servo_states 仍是目标缓存。首次冷启动探测在 0.45 s 超时，随后 IMU、电池及初始化服务有回复。仅增加 1.5 s 发现等待后复核，无法凭此确认超时根因。关闭 start_app_node.service 后确认旧进程退出且 /dev/rrc 空闲，加载 Humble → ros2_ws → vendor_feedback_candidate_task02_readonly。通过临时 systemd unit 单独运行增强 RRC，启用 READ_ONLY_TRIAL，10 Hz、每通道 0.1 s，保留原厂永久配置。未启动 bringup 或 init_pose。

|约 60 秒静态观测|原厂 get_state|增强只读 pulse_state|
|---|---:|---:|
|有效组 / 观测组|568/568|600/600|
|实测频率 Hz|9.45|10.00|
|J4 范围 Pulse|214–221|213–221|
|J4 相邻变化 >3 Pulse|3|4|
|相邻反馈名义 FK 差 P95 / 最大 mm|1.21 / 2.82|1.46 / 2.85|

增强 raw_feedback 收到 601 组，601 组完整。600 个 pulse_state 均按序号匹配原始组，组内 ID、有效标志、时间顺序和 500 ms 时效通过，序号无缺口。两类话题独立订阅，计数相差一组。原厂记录客户端往返时间，增强记录驱动组内耗时，不作直接延迟比较。两次不是并行采集，整车负载也不同。

增强原始帧 J4 出现 216→221→216、217→213→217。逐段解码均为 ID 4、位置命令 0x05、返回码 0、外层校验通过。增强反馈在到达 ROS 前已包含变化，不能归因于客户端缓存，也不能由回包单独判定机械运动、传感器噪声或供电状况。该构型 J4 单独 5 Pulse 对应名义 FK 差 2.82 mm。没有独立 TCP 测量。反馈跳变门限仍不满足，不能恢复实机连续测试。

**步长离线对照。** 以复核原厂窗口的最后读数 [503,761,15,217,501,505] 为种子，20 mm 总长不变。D 组叠加绕基座 Z 正转 10°，对应每段最大关节变化绝对值与量化后终点残差如下。没有修改 10 步原始任务的验收结果。

|分段数|每段平移|每段主关节变化|名义终点位置残差|
|---|---:|---:|---:|
|10|2 mm|4–5 Pulse|1.04 mm|
|4|5 mm|10–11 Pulse|1.19 mm|
|2|10 mm|21 Pulse|1.59 mm|

历史 Phase 1.2 外伸从固定起点到第 1 和第 6 个参考点的直线距离为 15.28、97.01 mm，对应名义误差 4.34、5.57 mm。六个点共用一条轨迹，目标方向和构型也在变化，不能证明固定误差模型。后续先交叉核实静止时的原始读数，再比较同方向、相近初态、相同总位移的 2/5/10 mm 分段。沿用插值、重审与异常保护。先试 5 mm，不把离线分段当作新 VLA 动作。

**复核入口。** 车端 ~/zsy_projects/data/experiments/phase14_followup_20261217_uUMEDr/ 保存原始帧、monitor.py、comp.py 与本次实际使用的 switch_readonly.sh。切换脚本只适用于原厂独占且重新现场批准后，不重复运行。使用 systemctl status idc-rrc-readonly-1797494207.service、sudo fuser -v /dev/rrc、ros2 topic echo --once /idc_vla/real/feedback/pulse_state 核对。服务为临时单元，重启后需重新审计。只读节点不接收运动，Phase 1.4 的 verify_window 仍只接受原厂。后续若进入增强控制需另行审核并验证对应反馈接入，不可仅改身份判定。恢复原厂完整服务可能触发自动运动。
