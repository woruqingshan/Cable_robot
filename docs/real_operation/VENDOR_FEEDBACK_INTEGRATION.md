# 厂商驱动内持续真实舵机反馈：Task 02 候选集成

> 2026-12-07｜`SOFTWARE_PASS`；10分钟只读反馈 `LIVE_PASS`；完整厂商 bringup 下机械臂、夹爪与真实反馈共存 `PASS_WITH_LIMITATIONS`。底盘物理位移 `NOT_RUN`。本页记录源码审计、隔离构建和现场步骤。**不要在另一驱动仍持有 `/dev/rrc` 时运行候选驱动。**

## 1. 审计基线与调用链

审计时仓库分支为 `feat/real-operation-pipeline`、HEAD `6488d7061b3e02a559b4cd349b8b60caf00fb9e6`，工作区干净。2026-12-07 只读核验：`start_app_node.service` active / `Restart=always`，其 `ros_robot_controller` 子进程是 `/dev/rrc→/dev/ttyACM0` 唯一打开者；独立研究反馈驱动未运行。厂商源码与 build 中节点 SHA256 为 `4d37d84c6eff0629f5f73ddca2b140cc0af555175fe3f68f8a3359123a716627`，SDK SHA256 为 `c4dd48f3176a5dce1e8331846691ce995c0b3c2f79341cfc6c9e89dce1418a89`。PID、服务状态须在现场重新核验。

| 功能 | 实际路径 |
| --- | --- |
| 臂/夹爪 | `/servo_controller` → `controller_manager` 的 `ServoManager`（更新**目标缓存**）→ `/ros_robot_controller/bus_servo/set_position` → 厂商节点 `Board.bus_servo_set_position` → RRC。`/controller_manager/servo_states` 保持目标缓存语义。 |
| 底盘 | 厂商上层 → `/ros_robot_controller/set_motor` → `set_motor_state` → `Board.set_motor_speed` → 同一 RRC。 |
| 位置服务 | `/ros_robot_controller/bus_servo/get_state` → `get_bus_servo_state` → `Board.bus_servo_read_position`（命令 `0x05`）→ 串口回复。 |
| 停止/扭矩 | `/ros_robot_controller/bus_servo/set_state` → `Board.bus_servo_stop` / `bus_servo_enable_torque`；原回调及发送语义保留。 |
| IMU、按键、手柄、SBus、电池等 | 同一 `Board.recv_task` 解帧并分发既有队列，原发布线程继续运行。 |

原 SDK 只有一个 `Board` 和一个串口、一个接收线程；总线回复进入容量为1的共享队列，`bus_servo_read_and_unpack()` 在 `servo_read_lock` 下使用无界 `queue.get(block=True)`，未检验回复 ID/命令。`buf_write()` 原来没有跨线程写锁及短写检查。持续六路读取若直接调用原服务，会引入无界阻塞、回复竞争和写帧交错风险。研究驱动已在单独接管 RRC 时验证持续读回与多次 Jog，但其维护模式、专用 Socket、AUTH 和动作门控不适合复制到厂商控制体系；协议也没有请求序号或舵机内部采样时间。

## 2. 候选实现及边界

仓库的 [`patches/jetrover_vendor_feedback/`](../../patches/jetrover_vendor_feedback/) 包含固定 SHA 的隔离候选构建器、纯 Python 事务/采集模块和测试。构建器只复制厂商 `ros_robot_controller` 包到独立 `src/`，修改复制件的两个文件并加入 `vendor_feedback.py`；**不编辑** `/home/ubuntu/ros2_ws/src`、原厂 install、systemd 或固件。

- `Board.buf_write` 对全部原厂发送共用一把写锁、检查短写；控制报文和原厂回调的实现保持原样。
- 启用反馈时，原厂位置查询服务与采集线程共用 `servo_read_lock`、有限读超时及 CRC 通过后的 ID/命令匹配；不再消费彼此的回复。接收线程故障显式报告。关闭反馈时，原厂读取路径保持原行为（包括其原有无界等待限制）。
- 采集器默认关闭；显式启用后默认 10 Hz、单路读超时 0.1 s，可设 1–20 Hz / 0.01–0.5 s。每轮按 ID `1,2,3,4,5,10` 顺序读，普通错误只使本轮或本路无效，后续路和下一轮继续。全路无回复时最多每轮约六个有限超时，不忙循环，不重开串口。
- 逐路最近有效 Pulse 与接收时间单独保留；`raw_pulses` 仅代表本轮完整且新鲜的六路，旧值不补入。错误行含 ID、主机请求时间、TX/RX 帧和错误类型；诊断事件仅在内存保留有界最近128条。超时后的同键首个回复被隔离，迟到/错误/CRC 帧记录诊断；由于协议无 nonce，**不能严格证明相同 ID/命令的内层回复归属**，主机接收时间也不是舵机采样时间。
- 新增 `std_msgs/String` JSON Topic：`/idc_vla/real/raw_feedback`、`/idc_vla/real/feedback/status`、`/idc_vla/real/feedback/pulse_state`。旧上层 `RobotStateProvider` 和 `handeye_collect` 的必需字段在模拟报告中通过；`source_type=unknown`、`physical_calibrated=false`、`canonical_observation_eligible=false`。`motion_permission=null` 明确表示此候选不实施研究 Motion AUTH；厂商控制权限语义未改变。临时 `IDC_VENDOR_FEEDBACK_READ_ONLY_TRIAL=1` 只在单节点静态验收时使用：不注册任何控制订阅，也不发送原厂节点的启动零速/PWM offset 帧；普通模式仍执行完整原厂逻辑。

## 3. 软件验证与候选资产

2026-12-07 在 JetRover 使用原厂精确源码构建，假串口/隔离逻辑 **13 passed**，包括原控制方法 AST 与运动帧不变、并发写入、双读取者、单次与连续超时、逐路有效值、错误与 CRC 记录、迟到回复隔离、满队列、只读模式静态防运动检查、接收线程故障，以及 `RobotStateProvider` / `handeye_collect` 数据契约。原项目 `test_r1_raw_feedback.py` 和 `test_feedback_gate.py` 回归 **34 passed**。`colcon` 增量编译 `ros_robot_controller` **PASS**；包前缀与导入路径指向隔离 overlay。测试本身没有打开第二个 RRC 或发送实机控制命令。

隔离候选根目录：`/home/ubuntu/zsy_projects/runtime/vendor_feedback_candidate_task02_readonly/`；构建清单为 `candidate_manifest.json`，`baseline/` 保存原厂节点、SDK、launch 和舵机配置原件与哈希。候选源码与安装文件 SHA256 一致：节点 `9cc19d0e640fabdcc92b63a559a01f119d949b2a687f2eafeacc0c0cc088412a`、SDK `38bf1cc16f504a5e26d0ec0207acf11781c238a82a0f27987f30f6b30aab1810`、反馈模块 `e1daef9a9ea7cdd49a2847822ddc82936127c5bd0e8c50cb9870e34b538fa175`。原厂包仍原样保留，回滚无需文件覆盖。候选磁盘目录不等于运行中的版本。

复现软件验证：

```bash
cd /home/ubuntu/zsy_projects/Cable_robot
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
STAGE=/home/ubuntu/zsy_projects/runtime/vendor_feedback_candidate_task02_readonly
export JETROVER_VENDOR_SOURCE_ROOT=/home/ubuntu/ros2_ws/src/driver/ros_robot_controller/ros_robot_controller
export JETROVER_VENDOR_CONFIG=/home/ubuntu/ros2_ws/src/driver/servo_controller/config/servo_controller.yaml
export PYTHONPATH="$STAGE/source_tools:$PWD/workspace_analysis/src:$PWD/cable_robot_vla:$PWD/camera/ros2/handeye_calibration:/home/ubuntu/zsy_projects/runtime/python:$PYTHONPATH"
PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q -p no:cacheprovider "$STAGE/source_tools/test_candidate.py" "$STAGE/source_tools/test_vendor_feedback.py"
source "$STAGE/install/local_setup.bash"
ros2 pkg prefix ros_robot_controller
```

重新构建时使用新的空 `STAGE`，执行 `python3 patches/jetrover_vendor_feedback/build_candidate.py --vendor-package /home/ubuntu/ros2_ws/src/driver/ros_robot_controller --output-src "$STAGE/src"`，再在该目录执行 `colcon --log-base log build --base-paths src --packages-select ros_robot_controller --build-base build --install-base install`。构建器遇到原厂 SHA 改变或输出已存在会拒绝，避免混用版本。

## 4. 现场切换与验收

切换会停止 `start_app_node.service` 下的整车 bringup，可能中断底盘、相机、厂商控制及其他节点。2026-12-07 用户现场授权**只读**切换后，已核对当时原厂 PID、USB 身份与源码哈希，停止整车服务，确认 RRC 释放，再单独启动临时只读候选节点。该候选无控制订阅，节点 `/ros_robot_controller` 发布六路有效 Pulse 与状态；唯一 RRC 打开者为候选进程。没有修改永久开机配置。

```bash
STAGE=/home/ubuntu/zsy_projects/runtime/vendor_feedback_candidate_task02_readonly
systemctl status start_app_node.service --no-pager
readlink -f /dev/rrc
sudo fuser -v /dev/rrc
sha256sum "$STAGE"/install/ros_robot_controller/lib/python3.10/site-packages/ros_robot_controller/{ros_robot_controller_node,ros_robot_controller_sdk,vendor_feedback}.py
# 核对上节清单、现场批准后：
sudo systemctl stop start_app_node.service
sudo fuser -v /dev/rrc                 # 必须为空；否则停止，不启动第二驱动
sudo systemd-run --unit=idc-vendor-feedback-readonly-trial --uid=ubuntu \
  --property=Restart=no --setenv=IDC_VENDOR_FEEDBACK_ENABLED=1 \
  --setenv=IDC_VENDOR_FEEDBACK_HZ=10 --setenv=IDC_VENDOR_FEEDBACK_TIMEOUT_S=0.1 \
  --setenv=IDC_VENDOR_FEEDBACK_READ_ONLY_TRIAL=1 \
  /bin/zsh -c "source /home/ubuntu/.zshrc; source $STAGE/install/local_setup.zsh; exec ros2 run ros_robot_controller ros_robot_controller"
```

只读检查：`systemctl status idc-vendor-feedback-readonly-trial.service --no-pager`、`sudo fuser -v /dev/rrc`（唯一候选节点）、`ros2 node info /ros_robot_controller`（无控制订阅）、`ros2 topic echo --once /idc_vla/real/feedback/status`、`ros2 topic echo --once /idc_vla/real/feedback/pulse_state`。10分钟静态实验摘要存于仓库外 `real_operation_evidence/vendor_feedback_task02_20261207/read_only_10min.json`，由 [`monitor_readonly.py`](../../patches/jetrover_vendor_feedback/monitor_readonly.py) 生成：**5976/5976 组六路完整，0 错误，观测 9.959 Hz**；读取延迟 mean/P95/max 为 2.64/3.64/6.14 ms，报告间隔 P50/P95/max 为 100.00/100.23/121.44 ms。该结论只适用于只读单节点、静止状态。

经用户另行现场授权后，停止只读 unit、确认 RRC 无打开者，再用相同候选 overlay 临时启动完整 `ros2 launch bringup bringup.launch.py`。此路径包含原厂 `init_pose`，启动本身可能移动机械臂。2026-12-07 14:42 HKT 启动 `idc-vendor-feedback-full-trial.service`；`start_app_node.service` 保持 inactive，候选 `ros_robot_controller` 是 `/dev/ttyACM0` 唯一打开者。原厂 `/servo_controller`、`/ros_robot_controller/bus_servo/set_position`、`/ros_robot_controller/set_motor` 与 `/controller_manager/servo_states` 均保留原消息类型；六路反馈 Topic 同时发布。该状态是本次开机临时试验，不可照搬 PID 或推断重启后仍相同。臂和夹爪仍经原厂 `/servo_controller`，底盘仍经原厂 `/ros_robot_controller/set_motor`；反馈 Topic 只供读取。

完整 bringup 下的 **3分钟只读监视**：仓库外 `full_bringup_3min.json` 记录 1764/1769 组六路完整（99.72%），5 组无效，观测 9.824 Hz；错误含 ID1 两次、ID4 一次 `READ_TIMEOUT` 及其迟到回复隔离，序列错误 0，采集器继续运行且末尾状态有效。读取延迟 mean/P95/max 为 3.09/5.14/80.56 ms，最大报告间隔 499.94 ms。异常不能宣称为新鲜有效反馈，也没有使采集停止。原厂位置服务的只读调用有时返回空 `position`（同时 `success=True`，来自原厂回调的既有返回语义），也有调用返回真实 Pulse；该服务的偶发空值仍是兼容性限制，不能把它当作每次必得数据。

经现场逐项授权后的动态证据：原厂 `/servo_controller` 对 ID1 目标 513 Pulse 后，真实值由约 503 升至 510–511；第一次向 550 的 `ros2 topic pub --once` 在发布端打印但未改变原厂目标缓存或真实值，不能算成功。使用 `--wait-matching-subscriptions 1 --keep-alive 3` 对同一目标再发，缓存变为 550，真实 ID1 最高读到 551 Pulse。随后六路目标 `[900,400,200,180,500,500]`、4秒，原厂缓存全部更新，真实反馈读到 `[896,396,193,181,498,499]`，相应 90 秒监视区间 ID1 544→899、ID2 764→393、ID3 14→198。夹爪 ID10 由约499向550 Pulse、3秒，真实读到540；均不把目标缓存当真实反馈。监视文件分别为 `id1_550_3s_confirmed.json`、`multi_900_400_200_180_500_500_4s.json`、`gripper_500_to_550_3s.json`。动态监视中有少量 `READ_TIMEOUT`、迟到回复隔离和一次 `SerialTimeoutException` 写入失败，均使对应原始轮无效，之后采集继续；不能据此声称零误码或严格的协议级新鲜度证明。

底盘经现场授权尝试四轮各 0.05 rps、约1秒的低速发布；脚本设计在 `finally` 中发布零速，但该次终端回执被截断，无法独立证实正向命令已在控制板执行。之后**单独确认**四轮 0 rps 停止命令发布。现场未看到底盘移动，故**底盘物理运动 `NOT_RUN` / 未证实**，本轮不继续提高速度。Topic 有订阅不等于轮速或位移实测。反馈关闭及 5/20 Hz 对照尚未执行；当前10 Hz 是有依据的工作设置，不是已证明的全工况最优值。

已执行过的完整候选临时启动命令（重用前仍须重新核对设备、进程并取得相应现场授权）：

```bash
STAGE=/home/ubuntu/zsy_projects/runtime/vendor_feedback_candidate_task02_readonly
sudo systemctl stop idc-vendor-feedback-readonly-trial.service
sudo fuser -v /dev/rrc  # 必须为空，否则停止
sudo systemd-run --unit=idc-vendor-feedback-full-trial --uid=ubuntu \
  --property=Restart=no --setenv=IDC_VENDOR_FEEDBACK_ENABLED=1 \
  --setenv=IDC_VENDOR_FEEDBACK_HZ=10 --setenv=IDC_VENDOR_FEEDBACK_TIMEOUT_S=0.1 \
  /bin/zsh -c "source /home/ubuntu/.zshrc; source $STAGE/install/local_setup.zsh; exec ros2 launch bringup bringup.launch.py"
```

运行后先用 `ros2 topic type /servo_controller` 和 `ros2 interface show servo_controller_msgs/msg/ServosPosition` 复核消息类型。实际目标 Pulse 必须由现场用户确认；以下示例中的变量由现场设置，不在脚本中猜测：

```bash
read -r -p "现场确认的 ID1 目标 Pulse: " TARGET_ID1
ros2 topic pub --once --wait-matching-subscriptions 1 --keep-alive 3 \
  /servo_controller servo_controller_msgs/msg/ServosPosition \
  "{duration: 2.0, position_unit: pulse, position: [{id: 1, position: $TARGET_ID1}]}"
# 观察独立真实反馈，不用 /controller_manager/servo_states 目标缓存替代
ros2 topic echo --once /idc_vla/real/feedback/pulse_state
```

回滚原厂：先停止**实际正在运行的** `idc-vendor-feedback-full-trial.service` 或只读 unit，确认 `sudo fuser -v /dev/rrc` 为空，再 `sudo systemctl start start_app_node.service` 并核对原厂节点/串口。**原厂完整 bringup 包含 `init_pose`，重启可能发出机械臂初始化动作；当前现场授权不包含自动回滚到原厂服务，须另获确认。**若候选停止后串口未释放，不得启动第二驱动；先排查残余进程。原厂源码及安装树未改。正式开机配置变更另需审批。

## 5. 未完成验收

机械臂及夹爪原厂接口与六路持续反馈在本次临时候选进程中 `PASS_WITH_LIMITATIONS`；只有一次六路目标和一次夹爪目标，不是长期可靠性认证。底盘物理位移、反馈关闭/5/20 Hz 对照、原厂位置服务偶发空值的长期频率、真实迟到回复的绝对归属证明及永久开机部署仍 `NOT_RUN` 或未解决。实际最优频率和原厂整车长时间性能待后续按需求验证；不把名义 Pulse 当成已物理标定关节角。
