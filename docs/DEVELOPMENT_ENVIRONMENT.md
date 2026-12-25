# DEVELOPMENT_ENVIRONMENT — 开发与部署环境入口

> 公开仓库脱敏版：当前主机标识、连接入口及绝对环境路径使用占位符。完整核验记录仅在本地交付文件中；下述占位符须按本机配置替换，不是可直接执行的地址。数值输入、算法和实验结论未改变。

> 更新：2026-12-14｜本节为当前核验入口；后续带日期章节是历史可复现快照。IP、端口、进程、磁盘路径和硬件状态均需在使用时轻量核验。
> 当前开发限制见 [DEVELOPMENT_STATUS.md](DEVELOPMENT_STATUS.md)。本文件不含密码、Token、代理订阅或私钥。


## phase16-static

2026-12-19 · 固定环境相机，640×360 RGB 与配准 16UC1 毫米深度、CameraInfo、24 mm 棋盘。依次加载 Humble、原厂工作空间、Orbbec、项目与增强驱动 overlay，在仓库根目录使用系统 Python、OpenCV、NumPy 和 Matplotlib。先按现有流程核验 RRC 唯一持有者、增强反馈及双相机预览。此入口不拉起任何设备。

```bash
python3 -m deployment.local.phase16_live "$RUN/run" --seconds 150 --port 8767
# done.json 出现后在另一同环境终端分析，RUN 必须为事先选好的新实验根目录
python3 -m deployment.local.analyze_phase16 "$RUN/run/events.jsonl" "$RUN/results"
```

Mac 复用 8765 隧道，追加 `ssh -N -L 127.0.0.1:8767:127.0.0.1:8767 <jetrover>`，打开 http://127.0.0.1:8767/ 。8765 不通时检查原预览 wrist.jpg。8767 仅监听回环，检查 /status.json 的 now、frame.t、pulse[2] 和计数增量。超过记录时间后继续实时预览，计数为服务启动以来累计值，正式实验以独立文件为准。CSV 仅浏览器抽样。

重设显示基准不会改变特征搜索位置。布局变化后先检查 phase16_vision.py 的固定 ROI 和亮度条件，重新核验外壳与棋盘标注。反馈错误时检查原始数据及驱动身份，不以目标缓存代替。结束时前台 Ctrl+C 或核实监听进程后仅停止测量进程与对应隧道。未设自启，重启后重新核验设备和驱动。

## Phase 1.5 独立控制节点（2026-12-17）

本次两个临时 systemd 单元均使用 ubuntu、--collect、Restart=no。每个进程依次加载 Humble、原厂 ros2_ws/install/setup.bash、runtime/vendor_feedback_candidate_task02_readonly/install/local_setup.bash。目录名不能说明实际控制权限。

1. 获得现场切换确认后核实原厂整车 inactive、旧只读进程及单元身份一致，无外部控制源。仅停止已识别的旧只读单元，确认进程消失、串口字符设备在且 sudo fuser /dev/rrc 返回空闲。设备错误、占用或身份不明时停止切换。
2. 临时 idc-vendor-feedback-full-p15- 前缀单元仅运行 ros2 run ros_robot_controller ros_robot_controller，环境 IDC_VENDOR_FEEDBACK_ENABLED=1、IDC_VENDOR_FEEDBACK_READ_ONLY_TRIAL=0、IDC_VENDOR_FEEDBACK_HZ=10、IDC_VENDOR_FEEDBACK_TIMEOUT_S=0.1。初始化会写底盘零速和 PWM 1 零偏。未运行整车 launch 或 init_pose。
3. 单独 idc-p15-servo- 前缀单元设置 MACHINE_TYPE=JetRover_Mecanum，使用 ros2 run servo_controller servo_controller --ros-args --params-file <原厂工作空间>/install/servo_controller/share/servo_controller/config/servo_controller.yaml -p base_frame:=base_link。检查唯一 RRC 持有者、加载哈希、controller_manager 订阅、servo_manager 转发和 RRC 位置与停止接口。用 python3 -m deployment.local.phase15_feedback NEW.json 做两段静态检查，执行前另核验最新真实状态、限位和现场批准范围。
4. 未改开机配置。需要结束时先确认已停止运动，再按现场安排停实际 ServoManager 单元和增强 RRC 单元，复核串口。禁止依赖旧 PID 或自动启动整车。重启后重新辨识原厂服务和实际持有者，既有授权和静态数据不能直接复用。

## Phase 1.1 车端环境（2026-12-15）

已有 Humble、原厂工作空间及下节 Python 路径，另加入 vla_server/src。用[增强反馈候选](real_operation/VENDOR_FEEDBACK_INTEGRATION.md)时还须在原厂环境之后加载候选 install/local_setup.bash，匹配实际 RRC 的 Python 模块。沿用已安装的三文件候选，未重建。临时完整 unit 使用 idc-vendor-feedback-full- 前缀、Restart=no、--collect、增强反馈 10 Hz、超时 0.1 s。启动包含 init_pose，须独立现场批准。切换先停当前服务、确认串口空闲，禁止双驱动。结束或回滚时仅停止经核验的实际临时服务，重查串口，恢复完整原厂启动前重新确认。重启后核验 USB、启动会话、实际进程、订阅者、反馈有效性与设备限位。

P1、LONG 分别指车端实验根目录下 phase1_20261215、phase1_long_20261215。HIST_RUN 指 12 月 8 日 R1.7-Live 原始 run。仓库根下用 `python3 -m deployment.local.phase1_batch --data "$P1" --out "<新预演目录>" --request "<运行请求文件>"` 仅预演。请求字段见[本批摘要](real_operation/experiments/phase1_long_20261215/summary.json)的 request。经现场审核后同一入口使用全新输出目录和 --review 指向当前 plan.json，核对批次摘要并交互确认。撤销可用 Ctrl-C 或创建 $P1/STOP，软件停止依赖控制链路。不得沿用历史授权或自动回位。

若完整服务 active 但无 Topic，先核验 RRC 子进程和内核 USB 日志。DTR Errno 110 在创建反馈线程前发生，和执行器身份检查分开诊断。本次现场关机充电重启后恢复，根因未定。反馈偶发无效时保留失败证据，禁止以缓存代替。[报告与复核](real_operation/PHASE1_LONG_TRAJECTORY_20261215.md)。

## Phase 1 车端复现（2026-12-15）

使用现有 Humble、原厂 ros2_ws 和项目 Python 路径，另将 workspace_analysis/experiments 加入 PYTHONPATH。运行目录为车端仓库根，HIST_RUN 指向原始 R1.7-Live 数据。只读预演、真实反馈来源、STOP 和实测版本见[本轮报告](real_operation/PHASE1_ACTION_EXECUTION_20261215.md)。原厂 get_state 服务首次发现可能较慢，先预热并逐路检查设备限位。位置订阅者含本程序自身监听器，核对节点身份和数量，STOP 订阅者为原厂 RRC。执行器未常驻，无新开机配置。重启后重新核验 RRC 唯一持有者及 init_pose 风险，旧预演或批准不能复用。

## R3-D v2 本地隔离 IK 运行环境（2026-12-14）

本机Ubuntu22.04/Humble、PyKDL、系统NumPy1.21.5/SciPy1.8.0及原R3-B独立Pydantic/厂商resource prefix继续复用，未升级系统包。MoveIt core/kinematics均2.5.9，KDL插件已安装；本机APT缓存没有TRAC候选，MTC core候选0.1.3未安装。JetRover无现成专用MoveIt配置，本轮生成仅r3d_arm链的研究SRDF，以原joint1–5及URDF限位加载；只调用IK，不启动move_group或控制器。

登录shell会自动source `<EXISTING_ROS_WORKSPACE>/install`，其中TRAC-IK2.0.1曾污染头文件/运行库选择；未改/删除它。本轮从官方rolling固定8bb7afd440e4635601aa99a5920c0816ee5b595d构建2.2.0，源码 `<CHAT_DIR>/work/r3d/upstream/trac_ik`，独立库前缀 `.../trac_overlay`，桥接二进制 `.../final_bridge_build/r3d_ik_bridge`。显式trac_ik_lib_DIR、受控AMENT_PREFIX_PATH/LD_LIBRARY_PATH及实际进程maps/SHA核对防止混用；官方MoveIt TRAC插件本轮未构建，使用官方直接API。既有NLopt2.10.0在/usr/local，未重装。

Pink在 `<CHAT_DIR>/work/r3d/pink_venv`：pin-pink4.4.0、pin/libpinocchio3.9.0、NumPy2.2.6/SciPy1.15.3、qpsolvers4.13.0、quadprog0.1.13。初次宽松依赖选了URDFDOM6/TinyXML2 11，与Pin3.9所需soname不符；仅venv固定cmeel-urdfdom4.0.1及cmeel-tinyxml2 10.0.0后FK/积分通过。worker清空父PYTHONPATH并使用自身cmeel运行库，不把新NumPy注入系统ROS。完整固定依赖和API/许可证（含qpsolvers LGPLv3、quadprog GPLv2+）见 `requirements-r3d-pink.lock`、`r3d_technical_sources.json` 和R3-D审计证据。

所有新实验在 `<CHAT_DIR>/work/r3d/`，公开脱敏JSON/gzip/CSV、上游/源码/模型/二进制SHA、图像和测试在 `docs/model_adaptation/results/r3d_20261214/`。标准126条与诊断24条分开。BLAS/OMP单线程、native CPU含TRAC线程，启动成本不计，不能以单次数值宣称控制周期。Pink的0.05s dt仅数值积分，训练动作间隔仍未知。

RViz隔离域97/98且ROS_LOCALHOST_ONLY=1，研究JointState/Marker及RSP仅显示，未发送JointTrajectory；两组截图及所属进程组退出核验通过。IK桥使用隔离域96、stdio和禁用参数服务的本地节点，子进程退出即释放；最终无本轮IK/Pink/RViz残留。未启用永久服务、云端GPU或实机；重启后重新source ROS、厂商资源前缀/项目Python路径及独立runtime，再按[R3-D报告](model_adaptation/12_R3D_OpenSource_Retargeting_Validation.md)使用新输出目录。恢复旧基线只需停止引用新runtime，无系统包回滚或驱动切换。

实际构建入口 `build_r3d_ik.sh VERIFIED_SOURCE FRESH_RUNTIME` 已在第二个独立 `.../repro_runtime` 完整构建通过；不是未验证配方。全回归需显式R3D_BACKEND、R3D_TRAC_PREFIX、R3D_PINK_PYTHON及原C1_BACKEND，缺运行时会BLOCKED。当前本地用户负责push；不再重复尝试代理HTTPS认证或改用不同作者的API提交。

## R3-C 实际复用环境与复现（2026-12-13）

本轮沿用下节R3-B的Ubuntu22.04.5/Humble、系统PyKDL、NumPy1.21.5/SciPy1.8.0、RViz/MoveIt和独立Pydantic目录，无新依赖安装。`<CHAT_DIR>/work/r3c/env.sh`设置已有vendor_prefix、项目/Pydantic PYTHONPATH、PYTHONDONTWRITEBYTECODE和独立MPLCONFIGDIR；没有source厂商完整bringup。BLAS/OMP单线程，三worker跑独立案例；CPU与wall分别记录，不作实时保证。

复用原生backend `<LOCAL_REPO>/workspace_analysis/results/c3/assembly_build_20261104/build/collision_backend` 与既有rviz_snapshot；未声称重新编译overlay。运行身份、URDF/scene/backend SHA见[R3-C数值证据](model_adaptation/results/r3c_20261213/experiment.json.gz)。C1_BACKEND需显式指向已有有效二进制，缺失时测试会BLOCKED，不自动安装/绕过。跨机器需要从仓库C++源码在独立目录构建并记录新的运行身份。

AutoDL本轮SSH成功，fresh fetch成功且三端基线d2384d35；持久化链接解析至真实AutoFS/fuse.autofs数据挂载，200G/36G/165G；LIBERO/Base元数据大小23493/21402字节并可实际读取。r3a-cpu仍可用且无PyKDL，pi05环境缺失；不把资产可读等同推理就绪。未启动模型服务/GPU任务或改权重。

本轮所有实验写入 `<CHAT_DIR>/work/r3c/` 新目录；公开压缩数值、脱敏来源双哈希、静态科学图及实际RViz截图在 `docs/model_adaptation/results/r3c_20261213/`，完整私有证据保存在本地交付目录。两组最终RViz回放使用隔离ROS域94/95与ROS_LOCALHOST_ONLY=1，仅研究JointState/Marker，五方法动画切换明确标注；不向控制器发布JointTrajectory。截图辅助器等待正常退出，清理仅针对自己启动的进程组。无永久服务、无重启自动恢复；重开shell重新source ROS与独立环境，再按[R3-C报告](model_adaptation/11_R3C_Stage_Aware_Collision_Validation.md)启动新输出目录。

Git说明更正：此前R3-B发布最终由用户终端正常push d2384d35完成；GitHub连接的试探性提交没有移动正式分支。用户终端与代理执行环境的认证可用性可能不同，不能将一次代理push失败写成整台机器未配置令牌。本轮新提交/发布与AutoDL最终状态以交付commit和本地final_git_state.json实测为准；不使用不同作者的连接API提交替代指定作者。

## R3-B 本地 Ubuntu 与 AutoDL 核验（2026-12-13）

当前本地研究仓库 `<LOCAL_REPO>`，厂商只读源 `<VENDOR_SOURCE>`。Ubuntu22.04.5/x86_64、Humble、Python3.10、NumPy1.21.5/SciPy1.8.0、PyKDL/xacro2.1.1/urdf_parser_py/RViz/MoveIt可用。缺Pydantic后仅固定2.11.7及依赖到 `<CHAT_DIR>/work/r3b-python`。独立ament前缀 `.../work/vendor_prefix` 通过软链读取原厂description，不编译/修改原厂代码。重开shell先sourceROS，再设置该AMENT_PREFIX_PATH和项目/Pydantic PYTHONPATH。示例与通用运行脚本见[R3-B报告](model_adaptation/10_R3B_Real_Model_Workspace_Validation.md)。

当前AutoDL入口 `ssh -p <SSH_PORT> <AUTODL_ENDPOINT>`，实测主机与R3-A相同，不能套用历史5090实例；Ubuntu22.04.5、Python3.12.3、nvidia-smi报告RTX4080/32760MiB，GPU占用0，无计算进程。`<PERSISTENT_LINK> -> ../..<PERSISTENT_MOUNT>`，真实 `<PERSISTENT_MOUNT>`，AutoFS:<REDACTED_MOUNT_ID>、fuse.autofs、200G/36G/165G。Base/LIBERO/SmolVLA抽样均可读；LIBERO `_METADATA`完整小JSON SHA303a4e35…与保存动作checkpoint身份一致，未全量读取权重。

OpenPI长期目录干净c1e40ac360185778c98cf20da2820e22d2d415e7；`<AUTODL_PROJECT>/venvs/pi05`缺失，不能宣称推理环境就绪；r3a-cpu仍为Python3.12.3/NumPy2.2.6/SciPy1.15.3/Pydantic2.11.7、无PyKDL。8005/8006在/proc/net/tcp与tcp6无监听（ss缺失，不为诊断重装）。本轮未启动GPU、服务或隧道，未改权重和门控。SSH/Git使用已有认证，无凭证入库。

本地Ignition Gazebo6.16.0/Fortress及ros-ign桥已安装；厂商simulations只有description，无已恢复的world或仿真关节控制接口。本轮未运行Gazebo。RViz运行域91且ROS_LOCALHOST_ONLY=1，研究JointState/Marker只用于模型显示。复用既有collision_backend及RViz截图二进制，运行身份/哈希见结果；无新编译overlay，无永久服务。清理使用本轮独立进程组，最终无本轮模型发布/RViz残留；重启后按需重新运行，不自动恢复。

B0同步基线三端ac8716f6。最终源码版本以交付commit与输出final_git_state.json为准；实验中记录的基线HEAD、脚本SHA与已编译二进制身份分开保存。原始41组数据及历史展开URDF未恢复，JetRover未连接。环境完整机器可读审计见[environment_audit.json](model_adaptation/results/r3b_20261213/environment_audit.json)。

R3-B发布认证记录以文首R3-C更正为准：用户终端已正常push d2384d35；API试探没有更新正式分支。

## 性能实验与纯预览经验（2026-12-11）

有限性能实验复用现有只读反馈Monitor，独立记录源事务时间与订阅回调间隔，不能把回调到达延迟当作串口读耗时。A/B/C均保持10Hz反馈和相机配置；受控预览使用127.0.0.1:8766和固定2Hz请求，实验期间暂停原8765预览，避免重复采集/浏览器请求干扰。可复用入口deployment/local/benchmark_camera_performance.py只订阅、运行研究采集并保存指标，不启停设备或切换RRC。

原始数据、cProfile、资源、完整候选槽和日志在<ROBOT_PROJECTS>/data/experiments/dual_camera_performance_20261211/；仓库保存脱敏汇总。运行版本以各manifest源码哈希为准，不能将最终提交冒充旧实验的加载版本。新纯预览seconds=0默认仅维持实时缓存/统计与初始元信息，不再持续写PNG/NPY；record-preview-sensors显式恢复旧行为。普通有时长采集仍按原设置记录。120ms有界配对是显式可选项，默认latest和旧入口保持。[性能专项](real_operation/DUAL_CAMERA_PERFORMANCE.md)记录对照、限制和恢复方式。


## 双相机本地验收后运行入口（2026-12-11）

新增环境包安装于 <ROBOT_PROJECTS>/runtime/ros2_overlay/install/environment_camera_bringup；orbbec_camera来自 <ROBOT_HOME>/third_party/orbbec_ws/install。干净shell已验证 ROS Humble→厂商ros2_ws→Orbbec→项目overlay 的source顺序及cv_bridge/rclpy导入；新包构建后，旧终端必须重新source项目overlay并核对ros2 pkg prefix，不能仅依据磁盘安装目录判断可用性。

两个按需入口：`ros2 launch d405_bringup d405.launch.py`、`ros2 launch environment_camera_bringup environment.launch.py`。预览复用 `deployment/local/stage1_inspection.py --seconds 0 --preview-port 8765`（其余参数见[相机Runbook](../camera/README.md)）；HTTP仅绑定127.0.0.1。Mac已实测SSH本地转发127.0.0.1:8765→JetRover127.0.0.1:8765。此标准库HTTP/JPEG机制不依赖FastAPI；FastAPI属于云端模型HTTP服务。

当前已有只读候选transient服务idc-dualcam-readonly-20261211.service、Restart=no；原厂start_app_node.service inactive。无新永久自启项。原厂已有开机配置未变，重启后可能重新启动整车和DaBai，须重新核验RRC/相机所有者，不能照搬本次进程或自动恢复完整bringup。

Orbbec SDK序列号CH28A5300E4、固件RD2460；本次参数time_domain=device、enable_sync_host_time=true、depth_registration=true。D405 global_time_enabled=true、Sync Mode Off。这些设置未证明两设备曝光同步，本轮显式host_receive_diagnostic配对，原始source stamp保留，verified标志为false。底层SDK/驱动未修改。

原始数据、进程启动日志、参数dump、设备身份JSON、指标、资源和测试日志在 <ROBOT_PROJECTS>/data/experiments/dual_camera_20261211/；公开仓库仅保存汇总。360秒运行以文档提交c96872c为基线并记录实际未提交源码哈希，最终生命周期记录另有自己的来源哈希；Git HEAD不是所有历史进程版本。AutoDL本轮未参与部署，用户确认关机；历史22541入口一次轻量连接被关闭，不再重试，不启动GPU或模型服务。详细[审计和验收](real_operation/DUAL_CAMERA_20261211.md)。


## 2026-12-11 JetRover 实机审计

最新入口 `ssh ubuntu@<REDACTED_IP>`；历史别名可能不解析。干净 e3b919a 已快进到正式 GitHub 9c314235。origin 保留 GitHub SSH 地址，fetch 成功；Mac 历史工作区不参与开发或同步，不套用其他设备代理。

Ubuntu22.04.4/aarch64、Python3.10.12、ROS Humble；NumPy1.26.4、SciPy1.14.1、Pydantic2.11.1、pytest8.3.2。按 ROS Humble→厂商 ros2_ws→项目 runtime/ros2_overlay 加载；Orbbec 还需 <ROBOT_HOME>/third_party/orbbec_ws/install/setup.bash。干净shell以 ros2 pkg prefix 核验。urdf_parser_py 需 runtime/python；不要盲目重装。小车无rg，使用pathlib等已有工具；zsh历史文件损坏提示不影响SSH，本轮未修改它。

初始原厂 start_app_node.service active/Restart=always，原厂驱动唯一持有RRC，无研究反馈；环境相机由整车启动，D405未启动。用户已授权临时改为历史哈希核验的只读候选；原厂服务现已停止，只读候选以 transient idc-dualcam-readonly-20261211.service 启动，Restart=no，后续采集结果另记。严禁自动恢复可能init_pose的完整bringup。

实际环境相机为DaBai DCW、orbbec_camera1.5.11，而非旧ascamera_listener。独立入口在厂商peripherals/launch/include/dabai_dcw.launch.py；Orbbec安装前缀 <ROBOT_HOME>/third_party/orbbec_ws/install/orbbec_camera。D405 USB描述符序列号262723079832与SDK序列号262622274500不同，SDK身份与历史相同；不据此认定换机。D405 USB3 5000M，DaBai与RRC共享USB2祖先。

本次 sudo fuser 在整车停止后未及时返回；中止该只读检查后，使用 /proc/<pid>/fd 的readlink只读扫描确认串口已释放，再启动候选。后续此类扫描应设置timeout，不因诊断工具卡住盲目切换驱动。原始证据在仓库外 <ROBOT_PROJECTS>/data/experiments/dual_camera_20261211/。详见[双相机记录](real_operation/DUAL_CAMERA_20261211.md)。相机仅按需启动；不改永久开机配置。


## R2-D + R1.7-Live 双端环境快照（2026-12-08）

正式测试冻结 Git `c30dafb6d6c20d40b242c6b6bdcf02fb41292c61`，GitHub、JetRover、AutoDL 和 LIBERO `/health.source_revision` 一致；提交交接链 `7a8a44c→3204019→199aaa8→c30dafb`，见[专项报告](model_adaptation/07_JetRover_Real_Model_R2D_and_R17_Live.md)。此处的服务、PID 和端口是当时快照，不是永久部署。

JetRover `ssh <ROBOT_LOGIN>`，仓库 `<ROBOT_PROJECTS>/Cable_robot`；ROS2 `/opt/ros/humble/setup.bash`、厂商 `<ROBOT_VENDOR_WS>/install/setup.bash`、项目相机 overlay `<ROBOT_PROJECTS>/runtime/ros2_overlay/install/setup.bash`。本次经单独授权停止原厂 `start_app_node.service`，只读候选 `<ROBOT_PROJECTS>/runtime/vendor_feedback_candidate_task02_readonly/install` 由临时 `idc-r2d-readonly-feedback-3204019.service` 启动；候选不注册运动订阅，唯一持有 `/dev/rrc→/dev/ttyACM0`。D405 独立临时 `idc-r17-d405-camera-3204019.service` 使用项目 `d405_bringup`，RGB `/d405/wrist/color/image_rect_raw`，六路原始报告 `/idc_vla/real/raw_feedback`、状态 `/idc_vla/real/feedback/status`。本轮记录 RGB `848×480 rgb8` / `wrist_color_optical_frame`，反馈约10 Hz。当前只读部署**不具原厂整车运动控制能力**；恢复原厂完整 bringup 可能运行 `init_pose`，不得自动恢复。

JetRover `/usr/bin/python3` 为 ROS2 Humble 兼容环境，含 PyKDL、xacro、SciPy；`urdf_parser_py` 来自 `<ROBOT_PROJECTS>/runtime/python`。从仓库根目录运行只读 Shadow 客户端时，`PYTHONPATH` 需包含 `cable_robot_vla`、`vla_protocol/src`、`workspace_analysis/src`、上述 `runtime/python`。客户端入口 [`deployment/local/stage1_inspection.py`](../deployment/local/stage1_inspection.py) 使用 `--camera-id wrist_rgb --shadow-r2 --expected-policy-type pi05_libero --expected-native-space pi05_libero_osc_pose_native_v1 --expected-shape 10 7`，默认 Shadow 主机接收配对阈值20 ms；实际原始记录在 `<ROBOT_PROJECTS>/data/experiments/r17_live_20261208/`，仓库不保存大图或完整 JSON。厂商 Xacro/IK 离线工具在 [`r2_vendor_model_probe.py`](../workspace_analysis/experiments/r2_vendor_model_probe.py)，实际厂商模型、原始和展开哈希见专项结果。只读原厂六路服务工具在 [`vendor_servo_snapshot.py`](../deployment/local/vendor_servo_snapshot.py)；它的顺序组读没有设备时间戳，不替代带原始帧的连续反馈 Topic。

AutoDL `ssh -p 22541 <AUTODL_ENDPOINT>`，仓库 `<AUTODL_REPO>`，独立 `<AUTODL_PROJECT>/venvs/pi05/bin/python`、OpenPI `c1e40ac...`、checkpoint `<PERSISTENT_PROJECT>/models/pi05_libero`，本次 GPU RTX 5090。独立配置 `<AUTODL_PROJECT>/runs/r2d_r17_live_20261208/pi05_libero.yaml`（SHA256 `893cbe04...`）把 `source_revision` 固定到实验提交，服务仅绑定 `127.0.0.1:8006`；Base 环境与端口未修改。JetRover 经已核验 Host Key 的 SSH 隧道 `127.0.0.1:18006→AutoDL 127.0.0.1:8006`，仅供诊断。实验时配置文件、运行进程及 checkpoint 身份均已核对；重用前再次执行 Git、`/health`、RRC 所有者及端口检查。AutoDL 外网 shell 如需 GitHub，按实际需要加载 `<AUTODL_PROJECT>/runs/bootstrap/use_proxy.sh`，不记录代理凭证。

## R1.7 云端研究服务与双相机配置（2026-12-08）

本轮只使用 AutoDL `ssh -p 22541 <AUTODL_ENDPOINT>`，仓库 `<AUTODL_REPO>`、固定 Python `<AUTODL_PROJECT>/venvs/pi05/bin/python`、LIBERO checkpoint `<PERSISTENT_PROJECT>/models/pi05_libero`、OpenPI `c1e40ac...`。当次 `nvidia-smi` 为 RTX 5090，模型实测 `cuda:0`；检查时 8005/8006 无监听，探针短时独占回环 `127.0.0.1:8006` 并在结束后关闭。Base 8005 未启动、未覆盖。完整命令、结果及约束见 [R1.7 报告](model_adaptation/05_Pi05_LIBERO_Dual_Camera_HTTP_R17.md)；旧端口/服务快照仍只适用于各自日期。

新增服务配置 [`deployment/cloud/config/pi05_libero.research.example.yaml`](../deployment/cloud/config/pi05_libero.research.example.yaml)：`pi05_libero`、`research_inspection_enabled=true`、`camera_adapter.missing_environment_policy=duplicate_if_unusable`、`legacy_real_rgb_as_wrist=true`，仅供独立研究推理。`source_revision` 示例为 `null`，部署时应填入实际提交 SHA。ROS2 `RealObservationNode` 新参数 `wrist_camera_topic`（空时沿用 `camera_topic`）、`wrist_camera_id`（空时沿用 `camera_id`）、`environment_camera_topic`（默认空）、`environment_camera_id=environment_rgb`、`max_camera_skew_s=0.05`、`camera_time_semantics_verified=false`、`environment_sync_policy=omit_unusable`。启用环境相机须明确 `wrist_camera_id=wrist_rgb`；真实双路时钟语义经核验后才能设置 verified。现有 `max_observation_age_s=0.5`、`max_sync_skew_s=0.02` 不因双相机而放宽。小车本轮未登录或构建，硬件运行配置仍以将来的现场核验为准。

## 当前环境快照与版本边界（2026-12-07）

| 对象 | 当前核验或最新可追溯记录 |
| --- | --- |
| Git | `feat/real-operation-pipeline`；Task 02 起点 JetRover、GitHub HEAD 均为 `6488d7061b3e02a559b4cd349b8b60caf00fb9e6`，工作区干净。提交后以新 HEAD 为准。 |
| JetRover | `ssh <ROBOT_LOGIN>`，`<ROBOT_PROJECTS>/Cable_robot`；2026-12-07 实测 Ubuntu 22.04.4 aarch64、Python 3.10.12。ROS2 Humble 安装于 `/opt/ros/humble`，厂商 underlay `<ROBOT_VENDOR_WS>/install`。 |
| 项目 ROS2 overlay | `<ROBOT_PROJECTS>/runtime/ros2_overlay/install` 提供 `d405_bringup`、`handeye_calibration`；`runtime/ros2_general_motion_overlay/install` 提供研究 `cable_robot_control` CLI，均为曾编译的独立 overlay，不是当前驱动进程身份。 |
| RRC 设备与切换前快照 | `/dev/rrc→/dev/ttyACM0`，VID:PID `1a86:55d4`、序列号 `5A25000846`。2026-12-07 14:29 前：`start_app_node.service` active、`Restart=always`，厂商 `ros_robot_controller` 为唯一串口打开者；厂商节点源码 SHA256 `4d37d84c6eff0629f5f73ddca2b140cc0af555175fe3f68f8a3359123a716627`。研究服务当时未运行。不可复用当时 PID。 |
| 历史研究驱动包 | 仓库外 `real_operation_deployments/general_motion_cf2a5ae5c63b11fe7f9e1a846fb50b3f4cb13289_continuous/` 为已软件测试且曾实机运行的研究冻结包，**当前未加载到厂商进程**；后续不作为长期部署架构，也不启动第二串口拥有者。 |
| Task 02 厂商集成候选及临时运行快照 | 2026-12-07 在 `<ROBOT_PROJECTS>/runtime/vendor_feedback_candidate_task02_readonly/` 构建独立 ROS2 overlay，`colcon` 只编译 `ros_robot_controller`；`candidate_manifest.json` 与 `baseline/` 保存候选及原厂文件哈希。14:29 经现场授权停止 `start_app_node.service`，启动 `idc-vendor-feedback-readonly-trial.service` 单节点，10分钟5976/5976组六路完整。再经单独现场授权停止只读 unit，于14:42启动候选 `idc-vendor-feedback-full-trial.service` 完整厂商 bringup；最后核验时后者 active、前者 inactive、`start_app_node.service` inactive，候选节点唯一持有 RRC。完整模式环境变量 `IDC_VENDOR_FEEDBACK_ENABLED=1`、`IDC_VENDOR_FEEDBACK_HZ=10`、`IDC_VENDOR_FEEDBACK_TIMEOUT_S=0.1`，**未设置**只读 trial flag。臂与夹爪控制和反馈本次实机通过但有通信异常；底盘物理移动未证实。临时 unit 与 PID 不保证重启后保持。见[集成说明](real_operation/VENDOR_FEEDBACK_INTEGRATION.md)。 |
| D405 与标定 | D405 历史实测 RGB8/Depth 848×480、固件<REDACTED_IP>，安装于 `link4`；当前相机节点是否运行未核验。原始 `handeye_session_002`、`_003` 与合并14张的 `handeye_session_002_003_merged` 在 `<ROBOT_PROJECTS>/data/calibration/`。正式初版结果在合并目录 `results/solve_20261202T052218Z/`；见[手眼报告](real_operation/calibration/HANDEYE_INITIAL_RESULT_20261202.md)。 |
| π₀.₅ 历史云端 | 最新实测为2026-11-30：AutoDL `ssh -p 29876 <AUTODL_ENDPOINT>`，工作目录 `<AUTODL_PROJECT>/`、长期存储 `<PERSISTENT_PROJECT>/`；RTX 4090 D、Python 3.11.14、JAX 0.5.3、独立 `venvs/pi05`、openpi-RLT `c1e40ac...`、锁定 LeRobot `0cf8648...`、Orbax Base 权重。云端 `127.0.0.1:8005`、JetRover 端历史隧道 `127.0.0.1:18005`。**Task 02 当时未登录 AutoDL**；R1.5 的同日后续核验见下行，服务/隧道仍未核验。重启前先检查，不能照搬11月进程。 |
| R1.5 AutoDL 历史快照 | 2026-12-07 已登录：固定 OpenPI checkout 与 `venvs/pi05` 可用，JAX 0.5.3 仅见 CPU、`nvidia-smi` 无设备；工作盘约 21 GiB、长期存储约 177 GiB 可用。只有长期存储 `models/pi05_base`，没有 `pi05_libero` 权重。R1.5 官方 LIBERO 统计副本仅 1,914 字节，置于工作盘 `runs/r15_assets/physical-intelligence/libero/norm_stats.json`；离线探针见[专项报告](model_adaptation/03_Pi05_LIBERO_Official_Contract_R15.md)。AutoDL 仓库 checkout 当时为干净的 `2589d5d`，低于本地/GitHub 已知 `b77309b`；未核验当前 8005 服务或 JetRover 隧道，不能把 11 月 GPU/进程快照作为现在状态。 |
| R1.6 AutoDL 当前核验 | 2026-12-08 新 SSH 入口 `ssh -p 22541 <AUTODL_ENDPOINT>`。`<PERSISTENT_LINK>` 指向已挂载 `<PERSISTENT_MOUNT>`；LIBERO checkpoint 位于 `<PERSISTENT_PROJECT>/models/pi05_libero`，Base 位于相邻 `pi05_base`，两者未互换。RTX 5090 32 GB、驱动595.71.05、sm_120；`venvs/pi05` 为 Python3.11.14、JAX/JAXLIB/CUDA12插件0.5.3，GPU `cuda:0` 已通过 JIT 与真实 LIBERO 推理，OpenPI 仍 `c1e40ac`。AutoDL `Cable_robot` 于本轮从干净的 `2589d5d` 安全快进到 `82313f4`。工作盘约21 GiB、长期存储约165 GiB空闲。仅执行离线脚本，未检查或启动 8005 服务、隧道及小车。见[R1.6 报告](model_adaptation/04_Pi05_LIBERO_Real_GPU_R16.md)。 |
| SmolVLA 历史环境 | 2026-11-26 实测 `venvs/vla-model` Python 3.12.3、torch 2.8.0+cu128、LeRobot 0.7.1 与 checkout `ff0acf5...`；`lerobot/smolvla_base` revision `5e8d12a...`。旧 RTX 4080 / 端口8000 / SSH <SSH_PORT> 仅属 Stage 1 历史部署，当前是否存在 UNKNOWN。 |

AutoDL 访问外网的历史代理脚本为 `<AUTODL_PROJECT>/runs/bootstrap/use_proxy.sh`，每个新 shell 需按实际环境核验后 `source`；不记录凭证。真实模型服务只有在 GPU、文件清单、已运行进程与配置均重新核验后才能恢复。厂商控制器和研究读回目前不能作为两个独立进程同时打开 RRC；不使用厂商目标缓存充当真实位置。

## 1. Git 仓库和工作方式

- Repository: `https://github.com/woruqingshan/Cable_robot`
- 当前指定工作分支：`feat/real-operation-pipeline`（用户要求沿用，不另建分支）。
- Stage 1 稳定证据锚点：`e77fa3d1cc18f3ead5a6b94438054e8048271436`。2026-11-26 生成本文件时远端 HEAD 为此提交；以之后实际 `git fetch` 为准。
- 本地开发机/Codex 可远程操作 AutoDL；AutoDL 运行模型相关环境；JetRover 运行 ROS2/真实传感器和控制。两端共享 Git 仓库与协议，运行依赖分离。
- 先检查工作区，不覆盖未提交文件；同步后再开发。只提交本轮相关文件；推送需符合用户授权。不执行 force push、reset --hard、clean -fd 等破坏性操作。

```bash
# 进入实际项目目录后执行
git status --short --branch
git remote -v
git fetch origin feat/real-operation-pipeline
# 如本地已有分支，确认无冲突后：
git switch feat/real-operation-pipeline
git merge --ff-only origin/feat/real-operation-pipeline
# 如本地不存在该分支：git switch --track origin/feat/real-operation-pipeline
git rev-parse HEAD
```

如果快进合并失败、工作区不干净或当前远端身份异常，先核对差异，不强行覆盖。上述 Git 命令是本轮建议操作流程，不代表本文件生成时已经执行了远端同步。

## 2. 2026-11-26 AutoDL 云端历史配置（SSH <SSH_PORT>）

```bash
ssh -p <SSH_PORT> <AUTODL_ENDPOINT>
cd <AUTODL_REPO>
```

| 项目 | 已知配置 |
|---|---|
| 根目录 | `<AUTODL_PROJECT>` |
| 代码 | `<AUTODL_REPO>` |
| 模型环境 | `<AUTODL_PROJECT>/venvs/vla-model/bin/python` |
| 历史运行版本 | Python 3.12 / PyTorch 2.8.0+cu128 |
| 历史 GPU | RTX 4080，Stage 1 实验记录；当前无卡模式，用户报告约2 GB内存 |
| Stage 1 云端记录 | `<AUTODL_PROJECT>/runs/stage1_20261124` |
| 推理绑定 | `127.0.0.1:8000`，不可直接暴露公网 |

当前不加载完整模型，不执行 GPU/CPU 完整 forward，不升级依赖。核查模型配置、统计和源码可在无卡模式完成；官方 processor 导入也可能超过内存限制，不能保证可运行。先用 `free -h`、`df -h` 和实际环境核对资源，不自动扩容、租卡或重启实例。

## 3. 网络代理与 GitHub 连通性

Stage 1 已验证的 mihomo 启动路径：`<REMOTE_HOME>/.local/bin/mihomo -d <REMOTE_HOME>/.config/idc-vla-mihomo`。已有环境脚本：`<AUTODL_PROJECT>/runs/bootstrap/use_proxy.sh`。

建议流程（先验证文件和进程，避免重复启动）：

```bash
pgrep -x mihomo || true
ss -ltnp
ls -l <REMOTE_HOME>/.local/bin/mihomo
ls -ld <REMOTE_HOME>/.config/idc-vla-mihomo
ls -l <AUTODL_PROJECT>/runs/bootstrap/use_proxy.sh
```

若确认历史代理未运行、配置目录与可执行文件仍有效，可按历史方式启动（在单独终端运行，或使用已有受管启动方式）：

```bash
<REMOTE_HOME>/.local/bin/mihomo -d <REMOTE_HOME>/.config/idc-vla-mihomo
```

在需要访问 GitHub/Hugging Face 的 shell 中加载代理环境：

```bash
source <AUTODL_PROJECT>/runs/bootstrap/use_proxy.sh
curl -I --max-time 15 https://github.com
git ls-remote --heads origin feat/real-operation-pipeline
```

仅在对应路径真实存在且端口与环境匹配时，才考虑用户另有的 `~/bin/mihomo -d ~/.config/mihomo`；`source /etc/network_turbo` 是历史备选，未作为 Stage 1 验收路径。代理端口以真实监听及脚本为准，不硬编码猜测。Git 若使用 SSH remote，HTTP 代理环境变量未必生效，按实际 remote/认证方式处理。不得打印包含订阅 URL、密钥或认证信息的配置，也不得为了连通性关闭 TLS/SSH 主机身份验证。GitHub 凭证由用户提供或使用已配置的安全认证。

## 4. SmolVLA checkpoint 与模型环境

| 对象 | 已知记录 |
|---|---|
| checkpoint | `lerobot/smolvla_base` |
| checkpoint revision | `5e8d12a6e2975b0e5e5fce7c8caf47c371d257b6` |
| 本地目录 | `<AUTODL_PROJECT>/models/smolvla_base` |
| LeRobot revision | `ff0acf5ee6434369eeeb9d26e76d1e2ddc20c0d2` |
| VLM backbone | `HuggingFaceTB/SmolVLM2-500M-Video-Instruct` |
| 历史 backbone revision | `4cde9d208e19519c36917aa170fffc7e381aa0ad`（历史记录，使用时核验实际 receipt/cache） |

本模型已经下载。用户 2026-11-26 提供的目录输出显示 `model.safetensors` 约865 MiB，另有 `config.json`、`policy_preprocessor.json`、`policy_postprocessor.json`、两个640字节统计文件及 README。不要重新下载整个模型或把权重提交 GitHub。

```bash
cd <AUTODL_PROJECT>/models/smolvla_base
ls -lh
# 只读查看配置，不加载权重
cat config.json policy_preprocessor.json policy_postprocessor.json
<AUTODL_PROJECT>/venvs/vla-model/bin/python - <<'PY'
from pathlib import Path
from safetensors.numpy import load_file
for p in sorted(Path('.').glob('policy_*_processor.safetensors')):
    print(p.name)
    for k,v in load_file(str(p)).items():
        print(k, v.shape, v.tolist())
PY
```

当前归一化审计发现见 STATUS 与专项分析。历史启动使用固定 checkout、checkpoint inventory/receipt 与官方 processors；实际 LeRobot checkout 和模型缓存路径从当前 server.yaml 与部署文件核对，不猜测目录或改写原始权重/统计文件。

### 未来有 GPU 时的历史服务入口（本轮不启动）

```bash
cd <AUTODL_REPO>
export PYTHONPATH="$PWD:$PWD/vla_protocol/src:$PWD/vla_server/src:$PWD/cable_robot_vla"
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
  ../venvs/vla-model/bin/python -m vla_server.app \
  --config ../runs/stage1_20261124/server.yaml
```

上述为 Stage 1 实测使用方式。启动前核对源码、配置和固定模型版本；确认8000端口没有重复服务。

```bash
curl --noproxy '*' http://127.0.0.1:8000/health
nvidia-smi
```

历史日志 `../runs/stage1_20261124/server.v2.log`，逐请求 diagnostics 位于同一 run 下。当前无卡模式不要运行 GPU 服务。

## 5. 2026-11-26 JetRover 实机历史配置

```bash
ssh ubuntu@<REDACTED_IP>
cd <ROBOT_PROJECTS>/Cable_robot
```

| 项目 | 已知配置 |
|---|---|
| 平台 | Jetson Orin NX，Ubuntu 22.04，ROS2 Humble |
| 厂商工作空间 | `<ROBOT_VENDOR_WS>` |
| 项目路径 | `<ROBOT_PROJECTS>/Cable_robot` |
| 相机 | Intel RealSense D405，librealsense 2.55.1 / ROS wrapper 4.55.1 / FW <REDACTED_IP> |
| 机械臂 | 五关节 ID1–5，夹爪 ID10；ID9 不参与本轮 |
| 舵机配置 | `<ROBOT_VENDOR_WS>/src/driver/servo_controller/config/servo_controller.yaml` |
| RRC | STM32，历史 `/dev/rrc` → USB CDC ACM；VID:PID 1a86:55d4，序列号 5A25000846 |
| 反馈 | 底层约20 Hz，状态发布约10 Hz；物理采样时刻未验证 |
| 原始实验目录 | `<ROBOT_PROJECTS>/real_operation_evidence/stage1_20261124T1834` |

以下是2026-11-26的历史启动参考。新 overlay 和目录以第9节为准：

```bash
source /opt/ros/humble/setup.bash
source <ROBOT_VENDOR_WS>/install/setup.bash
# 旧 stage1_camera_install 已于2026-11-30确认无依赖并删除；使用第9节的新 overlay
source <ROBOT_PROJECTS>/runtime/ros2_overlay/install/setup.bash
ros2 launch d405_bringup d405.launch.py
```

相机 launch 复用现有驱动；如 `idc-stage1-d405.service` 已运行，不重复启动。完整构建步骤见 Stage 1 User Guide。

| 数据 | 已知 ROS2 Topic / 格式 |
|---|---|
| RGB | `/d405/wrist/color/image_rect_raw`，rgb8，848×480，30 FPS配置 |
| Depth | `/d405/wrist/depth/image_rect_raw`，16UC1，848×480；深度单位尚未确认 |
| CameraInfo | `/d405/wrist/color/camera_info`、`/d405/wrist/depth/camera_info` |
| 反馈诊断 | `/idc_vla/real/feedback/status`；检查 valid、gate.error、motion permission |

### 串口独占与恢复边界

实验实际运行冻结包 `73aafa9`：`<ROBOT_PROJECTS>/real_operation_deployments/r1_f1_73aafa9ecac071206f17afb095eb938e5a56a670/run_feedback.py`。

原厂 ROS 驱动与研究反馈程序不能同时占用 RRC。历史 `/run` 中的 Restart=no 为临时维护保护，重启即失效；原厂启动重新运行不等于代码丢失。必须核验设备身份、实际串口所有者、PID 与运动安全后按授权执行维护流程。不得复制历史 PID、擅自重启 bringup、清锁、自动重试未知事务、刷写 STM32 或修改厂商系统依赖。`DEVICE_ERROR` 与 `READ_TIMEOUT` 均有真实记录；人工断电恢复曾通过，自动恢复没有验证。重新连接设备时不能假定反馈有效或运动已授权。

启动/恢复细节以 [STAGE1_USER_GUIDE.md](real_operation/STAGE1_USER_GUIDE.md) 与 [R1_SDK_MAINTENANCE_PLAN.md](real_operation/R1_SDK_MAINTENANCE_PLAN.md) 为准。

## 6. 2026-11-24 SmolVLA 端云通信历史配置

历史结构：JetRover `127.0.0.1:18000` → SSH 隧道 → AutoDL `127.0.0.1:8000`。

未来在 JetRover 建立隧道（先确认已核验的 SSH host key 和没有同端口旧隧道）：

```bash
ssh -fN -o StrictHostKeyChecking=yes -o ExitOnForwardFailure=yes \
  -p <SSH_PORT> -L 127.0.0.1:18000:127.0.0.1:8000 \
  <AUTODL_ENDPOINT>
curl --noproxy '*' http://127.0.0.1:18000/health
```

`/v1/infer` 是原正式路径；`/v1/inspect` 是 Stage 1 opt-in 研究检查路径，允许独立 `real_research_inspection_v1` profile，不授予执行权限。历史实测启动顺序为云端模型服务→SSH 隧道→相机→只读反馈→`deployment/local/stage1_inspection.py`。本轮仅离线开发，不建立实机隧道、不启用模型动作执行。协议、数据格式、实际启动命令和预期输出详见 [STAGE1_USER_GUIDE.md](real_operation/STAGE1_USER_GUIDE.md)。

## 7. 维护约定

- 环境变更时更新本文件，阶段性实验结果放入 STATUS 或实验报告。不要将历史配置自动宣称为当前实况。
- 认证信息只通过用户批准的安全方式提供；不要在终端输出、代码、Git 提交或文档中记录秘密。
- 环境入口文件可以包含必要连接地址和路径，但推送到共享/公开仓库前应核对访问权限及敏感信息；若需要对外发布，另做脱敏版本。
- 专项参考：[Stage 1 使用说明](real_operation/STAGE1_USER_GUIDE.md)、[云端部署说明](../deployment/cloud/README.md)、[历史 GPU 部署](../deployment/cloud/STAGE2.md)、[历史本地仿真联调](../deployment/local/STAGE23.md)。

## 8. 2026-11-26 只读环境核验

- Ubuntu 22.04.5；容器 cgroup memory.max=2147483648（2 GiB），free 显示宿主机内存，不作为容器额度。
- 数据盘约20G/50G，剩余约31G；登录横幅未发现 GPU，本轮未启动推理服务。
- 既有 Mihomo 原先未运行，已按第3节路径启动并加载既有代理脚本；GitHub fetch 成功。
- Python 3.12.3；通过 importlib.metadata（未导入模型）确认 torch 2.8.0+cu128、lerobot 0.7.1、transformers 5.22.2。
- 独立 LeRobot checkout HEAD 确认为 ff0acf5ee6434369eeeb9d26e76d1e2ddc20c0d2。
- 项目同步基线 e77fa3d；本轮为文档提交，不改变 Stage 1 实际运行源码版本。

## 9. 2026-11-30 新 JetRover 环境与独立 overlay

本轮通过 `ssh <ROBOT_LOGIN>` 核验新小车；仓库 `<ROBOT_PROJECTS>/Cable_robot` 同步至 `67ef5d19d1bd78d3577238f06d9271b174e45bb5` 作为开发起点，原工作区干净。系统 Ubuntu 22.04.4 aarch64、Python 3.10.12、ROS2 Humble；D405 USB `8086:0b5b`、序列号 `262622274500`、固件 `<REDACTED_IP>`。`/dev/rrc→/dev/ttyACM0` 是 `1a86:55d4`、序列号 `5A25000846`。`start_app_node.service` 运行厂商 bringup；厂商 `ros_robot_controller` 是唯一串口打开者，研究反馈进程未运行。进程 PID 会变化，不照搬本轮数值。

Python 运行依赖：NumPy 1.26.4、OpenCV 4.10.0-dev、`cv_bridge` 可用；单独安装 `python3-pykdl 1.5.1-2build1`，将 `urdf-parser-py==0.0.4` 固定安装到 `<ROBOT_PROJECTS>/runtime/python`。ROS apt 索引当时有签名过期/缺键问题，未绕过签名或批量升级。后续重装需核对包来源。实际展开 URDF SHA256 `47f65164e846490d5ca99ee4e3c6d88ff0902f9b976f73ac6978b99c10248851`；`base_link→link4` FK 使用 joint1–4，零位名义 z≈0.370129 m。D405 实际固定于 `link4`，由用户确认。

新目录：`runtime/ros2_overlay/{build,install,log}` 存放独立编译，`runtime/python` 存放独立 Python 包，`data/calibration` 存放仓库外的采集 session。四包 `cable_robot_control`、`cable_robot_vla`、`d405_bringup`、`handeye_calibration` 在独立 overlay 编译通过。详细构建、相机及采集命令见 [camera/README.md](../camera/README.md) 与[手眼标定流程](../camera/calibration/README.md)。

只读 D405 实测：RGB `/d405/wrist/color/image_rect_raw`，`rgb8`，848×480、`wrist_color_optical_frame`；Depth `/d405/wrist/depth/image_rect_raw`，`16UC1`，848×480、`wrist_depth_optical_frame`。两路 CameraInfo 均有时间戳。RGB 为 rectified，CameraInfo 的 D 仍非零，采集必须使用 P+零畸变；不再次去畸变。旧 `stage1_camera_build/install` 在新相机 overlay 实际启动核验后删除，释放约392 KiB。实验数据、部署、备份、厂商工作空间均保留。

启动标定 collector 时：

```bash
cd <ROBOT_PROJECTS>/Cable_robot
source /opt/ros/humble/setup.bash
source <ROBOT_VENDOR_WS>/install/setup.bash
source <ROBOT_PROJECTS>/runtime/ros2_overlay/install/setup.bash
export PYTHONPATH="<ROBOT_PROJECTS>/runtime/python:$PWD/workspace_analysis/src:$PYTHONPATH"
ros2 run handeye_calibration handeye_collect
```

该命令只订阅、检查并保存数据，不切换串口拥有者或授权运动。当前厂商驱动运行，缺少研究反馈，采样会拒绝。现场运动/驱动切换需另按审核方案执行。

## 10. 2026-11-30 π₀.₅ 实时联调后的实际运行状态

第5、8、9节中的“当前厂商驱动运行／云端无卡”描述是各自日期的历史快照。本轮新状态：JetRover 的厂商反馈驱动源码并未缺失，Stage 1 已验证的研究反馈冻结包 `real_operation_deployments/r1_f1_73aafa9ecac071206f17afb095eb938e5a56a670/` 仍在，35/35 个文件哈希匹配。原厂 `ros_robot_controller` 最初独占 `/dev/rrc`，研究反馈未运行；现场用户授权后，先在 `/run/systemd/system/start_app_node.service.d/91-idc-pi05-no-restart.conf` 设置本次开机 `Restart=no` 并确认生效，再仅对当时核验的厂商驱动子进程 SIGTERM，串口释放后启动 `idc-stage1-feedback.service`（`Restart=no`）。研究进程单独持有 RRC，六路反馈有效、约20 Hz，`motion_permission=false`。上述 PID 均不可复用；下次切换必须现场重新授权并核验。厂商驱动未自动恢复；重启后 `/run` 覆盖会消失，必须重新检查所有者和系统服务。

D405 由新独立 overlay 的 `ros2 launch d405_bringup d405.launch.py` 启动。JetRover 端通向 AutoDL 的独立 SSH 隧道使用 `127.0.0.1:18005 → <AUTODL_HOST>:29876 → 127.0.0.1:8005`。首次连接前，JetRover 扫描到的 Ed25519 指纹与本地已确认记录一致；随后启用 `StrictHostKeyChecking=yes`。本轮未使用旧 <SSH_PORT>/18000/8000 链路。实验完整复现见[π₀.₅ 实时报告](real_operation/experiments/pi05_live_20261130/experiment_report.md)。

AutoDL 是 Ubuntu 22.04.5、RTX 4090 D；已运行的 π₀.₅ 服务在 `127.0.0.1:8005`，GPU 占用快照约8581 MiB。实例仓库在实验结束后快进到 `b02f427`，但**服务进程实际加载时源码为 `67ef5d1`**，`/health.source_revision` 仍如实报告旧 SHA，本轮不重复加载模型。完整权重在 `<PERSISTENT_PROJECT>/models/pi05_base`，工作目录 `models/pi05_base` 是软链；Tokenizer、OpenPI checkout、`venvs/pi05`、启动配置 `<AUTODL_PROJECT>/runs/pi05_server.yaml` 位于实例数据盘。固定 `uv.lock` 和 SHA256 清单另在长期文件存储。启动配置已更新为下次使用的 `b02f427` 源码标记，原始运行配置与新配置分别另存于长期存储 `runs/pi05_server_live_67ef5d1.yaml`、`runs/pi05_server_resume_b02f427.yaml`；配置变更没有影响当前进程。云端后端仍只使用诊断零 State，真实 JetRover State 只进入研究协议与日志。

AutoDL 官方[实例数据说明](https://www.autodl.com/docs/instance_data/)指出普通关机保留实例环境与数据，但连续关机15天会释放实例并清空数据；本地系统/数据盘没有冗余承诺。关机前应确认长期存储资产和数据盘环境均在、配置可复现，并注意平台的实例释放/下架预警。**关机由用户自行操作**，本轮不释放实例。服务进程和 SSH 隧道在关机后不会保持运行；下次开机按 [PI05.md](../deployment/cloud/PI05.md) 检查资产、环境、服务和 GPU 后重建隧道。

## 11. 2026-12-01 JetRover 控制与反馈并行核验快照

小车已重启；第10节的串口切换只代表上次开机。当前分支及远端均为 `2589d5d`，工作区干净。`start_app_node.service` active、`Restart=always`，其厂商 `ros_robot_controller` 子进程是 `/dev/rrc→ttyACM0` 唯一打开者；`idc-stage1-feedback.service` inactive，`/run` 的上次临时覆盖已消失。2026-12-01 现场核验时 PID 分别为父829、驱动3808，**再次操作必须重新核验，不能照搬**。研究 raw/status Topic 不存在；当前 ROS 图有 `controller_manager`、`servo_manager` 和 `/servo_controller` 等厂商控制节点/Topic。单独 overlay 位于 `<ROBOT_PROJECTS>/runtime/ros2_overlay/install`，新终端加载其 `setup.bash` 后可解析 `handeye_calibration`。本轮没有启动采集或发送运动命令。

厂商进程实际导入 `<ROBOT_VENDOR_WS>/build/ros_robot_controller/ros_robot_controller/ros_robot_controller_node.py`，SHA256 `4d37d84c...`；反馈冻结包使用独立源码，节点 SHA256 `4a24e882...`。厂商运行节点没有 `readback_maintenance` 参数，不能因为反馈包已部署就假定当前进程在发布真实反馈。Teach CLI 经 `/servo_controller` 和厂商 `controller_manager` 发送目标；`/controller_manager/servo_states` 是目标缓存。研究驱动的维护模式关闭该传统运动链下游订阅，并仅接受单独审核的 A/B 指令。实际并行能力与最小兼容方案见[开发状态](DEVELOPMENT_STATUS.md)和[手眼标定操作说明](../camera/calibration/README.md)。

## 12. 2026-12-01 通用运动接口开发环境

本次开机新增运行快照：用户现场授权后，研究服务 `idc-general-motion-feedback-8fe7e71.service`（`Restart=no`）是 `/dev/rrc` 唯一打开者；父级 `start_app_node.service` 使用 `/run/systemd/system/start_app_node.service.d/91-idc-r1-no-restart.conf` 临时 `Restart=no`，仍 active、无重启。研究冻结包 `<ROBOT_PROJECTS>/real_operation_deployments/general_motion_8fe7e7178bd9096c15fd02c5dcf3d50fd579a88d_first_jog/` 来自干净源码8fe7e71，40/40文件哈希通过；策略在 `runtime/motion_api/first_jog_8fe7e71.json`，Socket 位于 `runtime/motion_api/driver.sock`（ubuntu、0600）。相机服务为 `idc-stage1-d405-8fe7e71.service`，RGB/CameraInfo 已实收。当前不自动切回厂商控制模式，重启后必须重新核验所有服务和串口拥有者。

本轮只读环境核验仍见第11节；没有更换当前 RRC 打开者。通用运动候选源码先复制到 JetRover `/tmp/idc_motion_candidate_20261201/`，从该目录在隔离 ROS 域117、假串口中运行31项测试。候选版 `cable_robot_control` 增量编译使用独立 `<ROBOT_PROJECTS>/runtime/ros2_motion_candidate/{build,install,log}`。随后同步最终提交 `5d359743`，从仓库源码完成28项定向测试，并增量编译到持久独立 `<ROBOT_PROJECTS>/runtime/ros2_general_motion_overlay/{build,install,log}`；`ros2 pkg prefix cable_robot_control` 指向该新安装目录，`ros2 run cable_robot_control teach_research_cli --help` 成功。没有重编厂商工作空间或启动真实驱动。冻结反馈包仍需在审核实际策略后另行准备，不能把 `/tmp` 候选源码视为运行来源。新终端在既有 `runtime/ros2_overlay/install/setup.bash` 后再加载 `runtime/ros2_general_motion_overlay/install/setup.bash`。

通用 Motion API 使用驱动用户独占目录中的 Unix socket，不对网络开放；`general_motion_socket_path` 与 `general_motion_limits_path` 两项配置必须同时存在才启用，原冻结反馈包缺少两项，仍默认禁止通用运动。反馈 API 是独立 ROS Topic，包括原始报告、状态与新增 `pulse_state`。准备包、启动、权限和交互命令见 [MOTION_FEEDBACK_API.md](real_operation/MOTION_FEEDBACK_API.md)。策略 JSON 与事件记录应在仓库外保存；示例数值不是物理标定或碰撞安全证明。

Stage 1 T1/T2 现场只读复核：当前厂商驱动继续占用 `/dev/rrc`，研究服务未启动，`runtime/motion_api/` 与 `driver.sock` 均不存在；三个旧 `feedback.json` 未启用通用模式。以示例限位生成的 `/tmp/idc_general_motion_packaging_diagnostic_20261201/` 仅验证打包（40个文件，尚未运行），不作为实机部署包。`runtime/ros2_overlay` 与 `runtime/ros2_general_motion_overlay` 均安装同名 `cable_robot_control`，已有 shell 环境可能使旧包优先；实际操作前以干净 shell 按顺序 source，并断言 `ros2 pkg prefix cable_robot_control` 是新 overlay，`handeye_calibration` 来自既有 overlay。

最终源码 `e4a2c14` 的打包诊断目录为 `/tmp/idc_general_motion_packaging_diagnostic_e4a2c14/`，40/40文件哈希匹配。新控制包在 JetRover 增量编译通过，CLI 缺服务时退出码2；`handeye_collect` 入口仍来自既有 overlay。该 `/tmp` 包仍使用未审核示例限位，不可启动；正式策略与冻结包尚待现场限位审查。
软件准备后已建立 `runtime/motion_api/`，所有者 `ubuntu:ubuntu`、权限0700；Socket 文件仍不存在。正式策略与冻结包仍待现场限位审查。上段“目录不存在”记录的是初始诊断快照。

## Phase 1.6-F 只读旁路

使用 JetRover 系统 Python 3.10、NumPy、SciPy、Matplotlib、OpenCV 和 ROS2 Humble。复用已运行的独立增强 RRC、原厂 ServoManager 和双相机网页。按本文件加载 Humble → 原厂 ros2_ws → Orbbec → 项目 overlay → 1208 增强 overlay，在仓库根目录沿用 Phase 1 的 PYTHONPATH。无需新驱动、模型、代理或新服务。检查 8765/status.json 的两路年龄与 8767/status.json 的外壳点、棋盘及新鲜时间。网页在原有限日志结束后仍能提供观测。本次影子进程单独保存数值。

原始数据位于车端实验根目录下 phase16f_ozBRV1/field/events.jsonl。取 RUN 为实验根目录中新建的独立子目录，OUT 为新建的空结果目录。历史相对路径见已提交 manifest.json，CHAIN 为对应 Phase 1.5 的 phase15_chain_20261219_igszvr 目录。下列均为只读观测或离线计算。

```bash
cp docs/real_operation/experiments/phase16f_20261219/manifest.json "$RUN/sources.json"
python3 -m deployment.local.phase16f_audit "$RUN/audit.json"
python3 -m deployment.local.phase16f_events "$RUN" "$OUT"
python3 -m pytest -q deployment/local/tests/test_phase16f.py
python3 -m deployment.local.phase16f_replay "$RUN" "$OUT" --chain "$CHAIN"
python3 -m deployment.local.phase16f_shadow "$RUN/field"
python3 -m deployment.local.phase16f_field_report "$RUN/field/events.jsonl" "$OUT/field"
```

单个已配对 JSONL 可代替 replay 的 RUN 参数，支持 kind=pulse、三列总线诊断数组或 matched_feedback 记录。运动记录使用 --chain 单独解释，避免按静态数据打分。历史配对行缺少接收时刻时仅按响应末时间回放，不能验证原始 DDS 延迟。现场采集独立校验实际时效。通信故障或命令出现即终止采集并留日志，不重启机器人。125 秒后旁路自然退出，或 Ctrl+C 终止该观察进程。重启后先复核设备和运行身份，旧记录不可恢复成执行计划。正式运动控制和准入未变更，停用旁路即回滚。

## 2026-12-22 手动恢复 JetRover

在小车 ubuntu 终端执行 `~/jet start`，仅检查用 `~/jet status`。入口软链接指向仓库 deployment/local/jet，换机时在仓库根执行 `ln -s "$PWD/deployment/local/jet" "$HOME/jet"`。仅现场人员在原厂初始化完成、机械臂静止、无其他任务、周围净空且能断电时运行 start。此操作授权停止已识别的 start_app_node 整车服务，包括其其他功能。增强驱动初始化有底盘零速和 PWM 零偏写入。脚本不发关节动作、不运行 init_pose、不改变开机项，不会阻止上电时原厂服务本身的初始化。

脚本加载 Humble、原厂、Orbbec、项目和增强 overlay，使用系统 Python 和已有依赖。检查驱动身份、串口独占、控制图与十组匹配反馈。按需启动两个独立相机、双图 8765 和测量 8767，已有正常服务保留。首次创建的临时单元不依赖 SSH 会话，不自动重启。默认参考当前静态布局（pilot、g4、偏移 −26/+44），外壳、棋盘和记录状态单列。READY 仅说明观测可用，运动仍需独立正式预检、布局复核及审批。测量日志在车端 data/experiments/jet_* 下，8767 录制一小时后仅预览。换布局或正式试验须建立新记录和基准。

Mac 连接时可用 ssh -L 127.0.0.1:8765:127.0.0.1:8765 -L 127.0.0.1:8767:127.0.0.1:8767 ubuntu@jetrover，按实际入口替换别名。保持隧道窗口开启。失败时看 NOT READY 和 systemctl list-units 'idc-*'、journalctl -u 实际单元名，先核实串口和控制源。脚本不会杀未知持有者，不自动回滚或重启整车。需停止时确认无运动，再依次手动停止本轮预览、相机、ServoManager 和增强驱动的具体单元，复核串口。

实测原厂 PID 3201，第一次切换时增强服务创建后串口尚未打开，早期版本提前报错。修复为有界等待后核验，现场复用已启动驱动继续恢复。增强 PID 7356、独立控制器 7599，十组反馈通过。单独停止测量后补启成功。再次 start 六个临时单元完全相同，未重复启动。8 项测试通过，含延迟打开模拟。修订后未再次重启整车。

## 2026-12-24 · Phase 1.8-B 服务器恢复

从服务器仓库根目录运行 [pi05_env.sh](../deployment/cloud/scripts/pi05_env.sh)。先核对分支和远端 SHA。小车是本轮唯一开发工作区，服务器只快进或运行相同内容的私有副本。

```bash
bash deployment/cloud/scripts/pi05_env.sh check
```

本次原 pi05 环境缺失。保留工作盘 venvs/vla-model（Python 3.12、torch 2.8.0+cu128 及 CUDA 库），在它上面加载隔离依赖，未原地修改。默认 venvs/pi05-b18 是各依赖目录的链接入口，依赖本轮私有 runs 目录，清理前先迁移。无需 activate。旧 Python 3.11 环境不适用本增量锁。变量 IDC_WORK、IDC_ASSETS、PI05_BASE_PYTHON、PI05_ENV 可改工作盘、持久盘、基础解释器、增量目录。

若增量环境丢失且基础 vla-model、持久盘 third_party/openpi-RLT 和 lerobot 的固定 Git 对象仍在，选择全新目录安装。需要网络时先检查代理进程及连通性，必要时加载工作盘 runs/bootstrap/use_proxy.sh。不会下载权重。

```bash
export PI05_ENV="$HOME/autodl-tmp/idc-vla/venvs/pi05-b18-new"
bash deployment/cloud/scripts/pi05_env.sh build
bash deployment/cloud/scripts/pi05_env.sh check
```

[增量清单](../deployment/cloud/requirements-phase18-overlay.lock) 来自实际导入路径。LeRobot 由本地 Git 以固定提交安装，保留 direct_url 身份校验。NumPy 1.26.4 配 ml_dtypes 0.5.1、tensorstore 0.1.74，避免新版 NumPy ABI 冲突。JAX 及 CUDA 插件 0.5.3。复用模式已测 GPU_IMPORT_PASS，全新合并安装未在空机器复现。check 不加载权重。正式 GPU 验收仍需实际推理。

私有目录 RUN 内放已比对哈希的历史 request.json，命名 replay.json。首次使用新目录，运行 `bash deployment/cloud/scripts/pi05_env.sh serve "$RUN"`。只监听 127.0.0.1:19853/v1/inspect。等待 DIRECT 后使用 SSH 转发，禁止公网绑定。仅对可信单用户机器开放本地端口。停止服务用前台 Ctrl+C。对照实验结束后脚本自行退出。[实验说明](model_adaptation/14_Phase18B_Real_Dual_GPU.md)。

## 2026-12-24 · D1 环境相机恢复

统一入口在项目 overlay 前补载 ~/third_party/orbbec_ws/install/local_setup.bash。USB 可见但图像未发布时，检查组件容器日志及实际进程 AMENT_PREFIX_PATH。若日志出现 Could not find requested resource in ament index，核对 orbbec_camera 组件注册。仅处理已核实失败的相机单元，保留 RRC 和控制器。GPU 离线批次见 [D1](model_adaptation/16_Phase18D1_RJ45_Target_Grounding.md)。

## 2026-12-25 · 1208 示教预演与 Tag 记录

`~/jet status` 确认观测，`~/jet teach` 只读预演。见 [手册](MANUAL_TEACH.md)。不与旧 driver.sock 研究驱动共享串口。

车端仓库根目录 bash 中按 deployment/local/jet 加载环境，仅在无同类记录进程时启动。TAG_RUN 指向新的私有目录，记录器独占创建 tag.jsonl；默认运行 2400 秒。record 文件存在期间额外存原始 PNG。超时保留日志，新会话另建目录。RGB、深度、相机身份和原始反馈不得上传 GitHub。

    source <(sed -n '/^base=/,/^export ROS/p' deployment/local/jet)
    umask 077
    export TAG_RUN=$(mktemp -d "$HOME/zsy_projects/data/experiments/tag_XXXXXX")
    nice -n 6 python3 -m deployment.local.phase16i_camera

8767 的 phase16_live 进程须带同一 TAG_RUN 环境变量才能读取附加的 live.json 和 tag.jpg。独立 systemd-run 需显式传入，原有默认启动不自动启用 Tag。仅重载只读网页服务时使用新输出目录，保留原驱动与 ServoManager。页面服务于本机，SSH 本地转发 18765→8765、18767→8767。浏览器计数非正式检测率。旧光流失锁不等于相机离线。若采集负载大，应检查 ROS 序号及时间戳，避免重复开启检测器。Tag 不可见、状态过期或配对失败时不准以缓存代替实测。
