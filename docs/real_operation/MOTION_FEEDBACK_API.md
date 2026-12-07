# JetRover 通用运动与真实反馈接口

> **状态提示（2026-12-07）：**本页主要记录独立研究驱动的开发与当时的切换操作。2026-12-02 现场已验证多次 Jog/SET、真实六路读回及14张手眼采集；当日新持续反馈包曾运行。2026-12-07 只读核验时，厂商 `ros_robot_controller` 是 `/dev/rrc` 唯一拥有者，研究驱动未运行。以下所有“当前服务”“待实机部署”均是对应日期的历史快照，不可照抄 PID 或直接运行第二驱动。下一阶段目标是将持续真实读回最小化融入厂商驱动，保留原控制路径；不继续扩展本页独立 Motion API。见[当前开发状态](../DEVELOPMENT_STATUS.md)。

**2026-12-02 修订，待实机部署：**新冻结包 `general_motion_cf2a5ae5c63b11fe7f9e1a846fb50b3f4cb13289_continuous` 已完成70项隔离软件测试、增量编译与40/40哈希校验，尚未替换当前服务。新逻辑对单次或连续读回错误只作无效样本与诊断记录，持续读取本轮其他 ID 和后续周期；没有错误次数暂停阈值。`pulse_state.raw_pulses` 仅代表当前完整有效六路；`last_valid_pulses`、`last_valid_response_received_at_ns` 与 `current_channel_valid` 用于显示逐路历史和有效性，历史值不参与 Jog。迟到或归属不确定的帧被记录并丢弃；由于协议没有请求序号，软件仍不声称严格证明内层采样新鲜度。下面关于 `PAUSED_NO_QUERY` 的文字属于旧冻结包历史行为。

2026-12-01 现场更新：ID1 `STEP 20 / DUR 2.0` 已取得真实反馈512→516 Pulse，但约35秒后 ID3 查询在100 ms内无回复，采集器按既有门控暂停。原始证据见 `docs/DEVELOPMENT_STATUS.md` 顶部。当前运行服务 `idc-general-motion-manual-57c68695.service` 为旧冻结包，故障不会随源码更新消失。修订代码只使 `REPORTED` 后的反馈 gate 故障立即撤销运动授权；仍不自动重试、调大读超时或恢复旧会话。JetRover 定向软件测试68项通过，增量编译通过，新包 `general_motion_cc76032d4edcbb66046c92433a179ffe76eaa9b6_read_timeout_guard` 的40个文件哈希匹配，但未启动。要继续实机测试，须先确定并批准安全的新通信会话建立方式，核对唯一串口所有者、现场静止状态和新包哈希；仅重启进程本身不证明控制板内部已清除迟到回复。**不要在当前 `PAUSED/READ_TIMEOUT` 会话继续 Jog。**

## Stage 1 手动控制修订（软件通过，待实机部署）

首测 `1+` 的 505 Pulse 帧 `aa55050701e8030101f9017c` 与历史成功的 4 轴位置帧 `aa55051001a00f0401f70102fc02030f0004db0080` 均使用现有 SDK 的位置指令格式；前者只指定 ID1，后者指定 ID1–4。历史实机记录中 ID1 从约503降至303并返回约499；首测 505 帧写出后真实反馈仍约499，原因尚未确定。`SENT` 不代表舵机执行。

当前源码移除了首测专用 5 Pulse、总位移、速度及窄 Pulse 区间限制。`STEP 20`、`DUR 2.0`、单轴 Jog 和完整六路 `SET` 可由现场用户指定；目标仅受 SDK 的 0–1000 Pulse 范围约束。运动时长为 0.02–5.0 秒，保留会话授权、反馈有效性、单一串口、写入检查和 `STOP`。时长结束后的有效六路真实反馈使命令进入 `REPORTED`，CLI 显示目标减实际的偏差；未到位本身不再锁故障或自动发送 STOP。反馈丢失、串口写入失败、运动结束后无有效反馈仍报错。`REPORTED` 表示取得一次真实反馈，不等于稳定或到位；现场采集前应再按 `P` 检查，并由 handeye_collect 自行执行静止性检查。

源码提交 `57c68695` 已同步 JetRover：定向测试21项通过，控制包独立 overlay 增量编译成功，CLI 入口可解析；新冻结包 `general_motion_57c6869521d6152b8b9d7f992143680e779dd4c4_manual` 的40个文件哈希全部匹配。新包**尚未启动**。旧 `8fe7e71` 研究驱动仍是唯一串口所有者，未重启或执行实机动作；其 `SETTLE_TIMEOUT` 故障不会因源码提交自行清除。切换前仍须核验当时服务、串口所有者与现场条件。下文早期部署诊断为历史记录，以本节修订状态为准。

更新：2026-12-01。分支 `feat/real-operation-pipeline`。本接口供手眼标定、视觉专家脚本与示教记录器复用；没有 VLA 动作入口，也没有位置 PID 闭环。本轮没有切换当前厂商驱动、使机械臂运动或取得手眼标定样本。

## Stage 1 T1/T2 当前部署诊断

2026-12-01 复核：`start_app_node.service` 仍为 `active`/`Restart=always`，厂商 `ros_robot_controller` 是 `/dev/rrc` 唯一打开者；`idc-stage1-feedback.service` inactive。三个已有 `feedback.json` 均来自通用 Motion API 开发前的冻结包，缺少 `general_motion_socket_path` 和 `general_motion_limits_path`。`runtime/motion_api/` 尚不存在；新驱动没有启动，所以 `driver.sock` 不存在。CLI 原先只启动客户端，现已增加启动前 `status` 握手：Socket 缺失或连接被拒绝会立即输出 `DRIVER_NOT_RUNNING` 并退出；驱动回应后显示 READY、六路真实反馈有效性和 Pulse。`DRIVER_NOT_READY` 表示 Socket 路径存在但状态请求未成功，不应授权运动。

当前提交的打包流程已用**示例限位**在 `/tmp/idc_general_motion_packaging_diagnostic_20261201/` 离线验证，生成40个受清单约束的文件，包含 GeneralMotionController、MotionApiServer 和两项配置。这个临时包的 Socket 指向 `/tmp`，**仅是打包诊断证据，不得启动或用于实机运动**。正式冻结包必须在现场审核六路实际 Pulse 安全范围后，以干净的最终 Git SHA 和仓库外策略文件另行生成。Stage 1 真实驱动启动、Jog、SET、采样及求解仍 NOT_RUN；不涉及厂商驱动融合。

最终源码 `e4a2c14` 又生成独立诊断包 `/tmp/idc_general_motion_packaging_diagnostic_e4a2c14/`：40/40文件清单哈希匹配，配置含 Socket 和限位路径，新 CLI 源码在包内。JetRover 定向软件测试30项通过，增量编译通过；缺后端时 `ros2 run ... teach_research_cli` 实测报 `DRIVER_NOT_RUNNING` 并以2退出。这些都没有打开串口。
随后已建立仓库外 `runtime/motion_api/`，权限0700、所有者ubuntu；这只准备私有 Socket 父目录。`driver.sock` 仍须由正式研究驱动启动后创建。

## 拓扑与权限边界

```text
Teach Research CLI / 后续本机专家脚本
  → 私有 Unix socket Motion API（同 UID + 会话 token + 120 秒上限 + 撤销）
  → UnifiedFeedbackNode 校验六路新鲜 Pulse、硬件 Pulse 范围和时长
  → 既有 ContinuousFeedbackCollector 事务队列
  → 唯一 Board / RRC 串口 → 舵机目标帧

同一 Board 的连续位置查询 → raw_feedback + feedback/status + feedback/pulse_state
                              ↘ handeye_collect（只读 C/Q）
```

`readback_maintenance=true` 仍关闭厂商 `/ros_robot_controller/bus_servo/set_position` 订阅。现有 `/servo_controller` 有多个厂商发布者，不接入新运动门控。`MotionPolicy` 的哈希绑定 A→B→A 历史模式仍在 `/reviewed_servo_command`，与通用位置模式互斥。驱动未配置 `general_motion_socket_path` 和 `general_motion_limits_path` 时，通用 Motion API 完全关闭。Socket 所在目录必须由驱动用户独占（0700），Socket 为0600；服务端检查 Linux `SO_PEERCRED`，仅接受同 UID 本机连接。授权还要求交互确认文本、非空现场授权记录、随机会话 token、到期时间和命令次数。**同 UID 主机账号是信任边界，确认文本本身不能证明物理现场安全**；实机启动仍须用户现场批准。Token 不写入仓库或日志。

## Motion API v1

使用 `cable_robot_control.motion_socket.request(path, operation, **payload)` 向本机 Unix socket 发送一行 JSON。`authorize(reference, confirmation, ttl_s)` 取得 token；`move(token, targets, duration_s)` 接受指定 ID（1–5、10）的整数 Pulse，可只发一个关节或完整六路；`status(command_id)` 查询命令与当前六路实际值；`revoke(token)` 撤销授权；`stop()` 是同 UID 本机无需 token 的紧急停止请求。`move` 响应 `ACCEPTED` 只表示校验与入队；`SENT` 表示串口完整写入。运动时长结束后的有效六路反馈使命令成为 `REPORTED`，同时返回实际 Pulse 和偏差；不要求目标误差落入阈值。配置中的六路范围必须为 SDK 有效值 0–1000 Pulse；这不代表物理无碰撞范围。

命令可进入 `ACCEPTED`、`SENT`、`REPORTED`、`STOP_QUEUED`、`STOP_SENT`、`STOP_FAILED`、`FAILED`、`CANCELLED`。`STOP_SENT` 仅证明停止帧写入，不证明机械臂已物理停止。接收后超过0.5秒未调度、反馈过期/中断、串口写入不确定、运动结束后无有效反馈、授权到期均关闭权限；运动中尽力在同一队列发送停止帧，不自动恢复或重试。完整事件写在仓库外 `general_motion_events.jsonl`，不记录 token。

## Feedback API

- `/idc_vla/real/raw_feedback`：原有约20 Hz 六路诊断原始报告，含逐路 Pulse、主机请求/回复时间、外层帧证据、有效性与序号。
- `/idc_vla/real/feedback/status`：约10 Hz，含采集器、读取 gate、运动权限、通用运动状态和故障。
- `/idc_vla/real/feedback/pulse_state`：新增约20 Hz `std_msgs/String` JSON 摘要：`valid`、顺序 `[1,2,3,4,5,10]`、六路 `raw_pulses`、逐路 `host_response_received_at_ns`、`sequence`、`gate_error`、`motion_fault`。无效时 Pulse 为 null，不用目标缓存补足。

上述时间是主机单调时钟，不是舵机内部采样时间；`source_type=unknown`、`physical_calibrated=false` 仍成立。`handeye_collect` 继续只读订阅原有 raw/status 并在 C 时检查稳定性、图像和 FK。`/controller_manager/servo_states` 是厂商目标缓存，不能替代此 API。

## 准备、启动与交互（只有取得本次开机现场批准后才执行驱动切换和运动）

先在 JetRover 核验 Git、USB 身份、唯一 RRC 打开者及 `start_app_node.service` 状态；**不可直接运行第二个驱动**。用[Stage 1 维护流程](STAGE1_USER_GUIDE.md)完成现场审核的单一拥有者切换，不能照抄历史 PID。批准前可做以下只读核验和冻结包准备；`approved_general_motion.json` 使用本版 `cable_robot_control/config/general_motion.example.json` 的字段及 0–1000 Pulse 范围，目标姿态由现场用户确认：

```bash
cd /home/ubuntu/zsy_projects/Cable_robot
git status --short --branch
git rev-parse HEAD
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
source /home/ubuntu/zsy_projects/runtime/ros2_overlay/install/setup.bash
source /home/ubuntu/zsy_projects/runtime/ros2_general_motion_overlay/install/setup.bash
ros2 pkg prefix cable_robot_control
ros2 pkg prefix handeye_calibration
sudo lsof -nP /dev/rrc
```

`ros2 pkg prefix cable_robot_control` 必须指向 `runtime/ros2_general_motion_overlay/install/cable_robot_control`。若终端预先加载了旧 overlay，旧包可能排在搜索路径前面；开一个干净的 shell 重新依次 source 上述四个 setup 文件并复核 prefix，不能只凭 `ros2 run` 找到同名入口就继续。`handeye_calibration` 应来自既有 `runtime/ros2_overlay/install/handeye_calibration`。

提交固定且工作区干净后，以下命令**只准备包，不启动驱动**。将已审核的策略放在仓库外，避免以后修改仓库版本而改变运行配置；路径中的 `<SHA>` 改为本次审核提交的完整 SHA：

```bash
cd /home/ubuntu/zsy_projects/Cable_robot
export PYTHONPATH="$PWD/cable_robot_control:$PWD:${PYTHONPATH:-}"
install -d -m 700 /home/ubuntu/zsy_projects/runtime/motion_api
python3 -m patches.jetrover_readback.prepare_feedback_stage \
  --output /home/ubuntu/zsy_projects/real_operation_deployments/general_motion_<SHA> \
  --vendor-directory /home/ubuntu/ros2_ws/src/driver/ros_robot_controller/ros_robot_controller \
  --recordings /home/ubuntu/zsy_projects/real_operation_evidence/general_motion_<SHA> \
  --general-motion-policy /home/ubuntu/zsy_projects/Cable_robot/cable_robot_control/config/general_motion.example.json \
  --motion-socket /home/ubuntu/zsy_projects/runtime/motion_api/driver.sock
```

现场批准并依[Stage 1 维护流程](STAGE1_USER_GUIDE.md)设置本次开机临时 `Restart=no`、核验并停止**当前**厂商驱动后，确认 `/dev/rrc` 无打开者。然后以**新冻结包**的 `run_feedback.py` 启动唯一驱动；下例中 `<SHA>` 必须替换为实际冻结包 SHA，命令本身不会授权运动：

批准后的切换检查顺序：现场确认静止、周围无人且有物理停止手段；读取当前 USB/RRC 身份、`systemctl show start_app_node.service -p ActiveState -p Restart -p MainPID`、`sudo lsof -nP /dev/rrc`、串口打开者的完整命令行与源码；核验新包清单及限位策略。按照维护方案在 `/run/systemd/system/start_app_node.service.d/` 写入本次开机临时 `Restart=no` 并 `daemon-reload`，验证生效；**只对刚核对的厂商驱动子进程**发送 SIGTERM，确认它退出、父服务未重启且 `/dev/rrc` 没有打开者。任一步与预期不同即停止，不用旧 PID、不发送 SIGKILL、不自动恢复厂商驱动。随后才运行下方单一研究服务。服务启动后先核对 `/dev/rrc` 唯一打开者、配置路径、Socket 权限、`feedback/status` 的 `valid=true`/无故障/运动权限初始关闭，再用 CLI 输入 `P`；不满足条件不授权运动。

在**取得本次现场批准且完成上述核验后**，临时覆盖与退出当前厂商子进程的命令模板如下；`<CURRENT_VERIFIED_DRIVER_PID>` 必须由当时的 `lsof` 和进程源码核对结果填写，绝不能照抄历史 PID。若覆盖文件已存在，先人工审查，不覆盖它：

```bash
sudo -n install -d -m 755 /run/systemd/system/start_app_node.service.d
test ! -e /run/systemd/system/start_app_node.service.d/91-idc-r1-no-restart.conf
printf '[Service]\nRestart=no\n' | sudo -n tee /run/systemd/system/start_app_node.service.d/91-idc-r1-no-restart.conf >/dev/null
sudo -n systemctl daemon-reload
systemctl show start_app_node.service -p ActiveState -p Restart -p MainPID -p NRestarts
sudo -n lsof -nP /dev/rrc
ps -fp <CURRENT_VERIFIED_DRIVER_PID>
sudo -n kill -TERM <CURRENT_VERIFIED_DRIVER_PID>
sudo -n lsof -nP /dev/rrc
systemctl show start_app_node.service -p ActiveState -p Restart -p MainPID -p NRestarts
```

每项结果须人工检查后才运行下一项；`lsof` 返回无打开者才能启动研究驱动。若异常，不继续下方启动命令，也不自动恢复原驱动。

```bash
STAGE_ROOT=/home/ubuntu/zsy_projects/real_operation_deployments/general_motion_<SHA>
sudo -n systemd-run --unit=idc-general-motion-feedback --uid=ubuntu \
  --property=Restart=no --property=KillSignal=SIGTERM \
  --property=TimeoutStopSec=15 --property=SendSIGKILL=no \
  --setenv=PYTHONDONTWRITEBYTECODE=1 \
  /bin/bash --noprofile --norc -c \
  "source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash; exec /usr/bin/python3 -B $STAGE_ROOT/run_feedback.py"
```

先检查 `feedback/status` 的 `feedback.valid=true`、`gate.error=null`、`motion_permission=false` 和 `pulse_state` 六路有效，再在两个终端分别运行：

```bash
# 终端 A：人工运动；启动时无授权，不自动运动
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
source /home/ubuntu/zsy_projects/runtime/ros2_overlay/install/setup.bash
source /home/ubuntu/zsy_projects/runtime/ros2_general_motion_overlay/install/setup.bash
test "$(ros2 pkg prefix cable_robot_control)" = /home/ubuntu/zsy_projects/runtime/ros2_general_motion_overlay/install/cable_robot_control || { echo WRONG_CONTROL_OVERLAY; exit 1; }
ros2 run cable_robot_control teach_research_cli \
  --socket /home/ubuntu/zsy_projects/runtime/motion_api/driver.sock

# 终端 B：采集；详见 camera/calibration/README.md 的棋盘参数
cd /home/ubuntu/zsy_projects/Cable_robot
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
source /home/ubuntu/zsy_projects/runtime/ros2_overlay/install/setup.bash
export PYTHONPATH="/home/ubuntu/zsy_projects/runtime/python:$PWD/workspace_analysis/src:$PYTHONPATH"
ros2 run handeye_calibration handeye_collect
```

终端 A 输入 `P` 查看真实六路 Pulse；输入 `AUTH` 并填写现场授权记录与完整确认文本；输入 `STEP 20`、`DUR 2.0`、`1+` 或 `1-`。`SET 1 <p1> 2 <p2> 3 <p3> 4 <p4> 5 <p5> 10 <p10>` 指定完整六路目标，由现场用户确认目标姿态。每条指令显示 `ACCEPTED`、`SENT`、`REPORTED`、实际 Pulse 和目标减实际的偏差；继续输入 `P` 可查看最新反馈。`STOP` 撤销授权并请求停止，`Q` 退出时撤销仍持有的授权。机械臂静止、反馈有效后，终端 B 输入 `C` 保存标定样本，`Q` 退出。现场急停优先于软件 STOP。

## 验证状态

修订版在 JetRover 的定向软件测试21项通过（含 Linux Socket 凭证及 ROS2 假串口集成）；控制包独立 overlay 增量编译通过，正式冻结包40/40哈希通过。新包启动与实机动作均未执行，不能据此认定机械臂已运动。
