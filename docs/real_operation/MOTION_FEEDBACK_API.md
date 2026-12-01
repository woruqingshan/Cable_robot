# JetRover 通用运动与真实反馈接口（软件实现，待实机运动验收）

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
  → UnifiedFeedbackNode 校验六路新鲜 Pulse、限位、步长、速度、时长
  → 既有 ContinuousFeedbackCollector 事务队列
  → 唯一 Board / RRC 串口 → 舵机目标帧

同一 Board 的连续位置查询 → raw_feedback + feedback/status + feedback/pulse_state
                              ↘ handeye_collect（只读 C/Q）
```

`readback_maintenance=true` 仍关闭厂商 `/ros_robot_controller/bus_servo/set_position` 订阅。现有 `/servo_controller` 有多个厂商发布者，不接入新运动门控。`MotionPolicy` 的哈希绑定 A→B→A 历史模式仍在 `/reviewed_servo_command`，与通用位置模式互斥。驱动未配置 `general_motion_socket_path` 和 `general_motion_limits_path` 时，通用 Motion API 完全关闭。Socket 所在目录必须由驱动用户独占（0700），Socket 为0600；服务端检查 Linux `SO_PEERCRED`，仅接受同 UID 本机连接。授权还要求交互确认文本、非空现场授权记录、随机会话 token、到期时间和命令次数。**同 UID 主机账号是信任边界，确认文本本身不能证明物理现场安全**；实机启动仍须用户现场批准。Token 不写入仓库或日志。

## Motion API v1

使用 `cable_robot_control.motion_socket.request(path, operation, **payload)` 向本机 Unix socket 发送一行 JSON。`authorize(reference, confirmation, ttl_s)` 取得 token；`move(token, targets, duration_s)` 接受指定 ID（1–5、10）的整数 Pulse，可只发一个关节或完整六路；`status(command_id)` 查询命令与当前六路实际值；`revoke(token)` 撤销授权；`stop()` 是同 UID 本机无需 token 的紧急停止请求。`move` 响应 `ACCEPTED` 只表示校验与入队；`SENT` 表示串口完整写入，不能当作舵机到位。命令到位必须在指定运动时间后取得连续反馈：至少10组六路、约0.8秒窗口内 Pulse 变化不超过3，且目标关节偏差不超过8，才成为 `STABLE`。实际限制取决于冻结包内经现场审核的 JSON 策略；示例默认单关节最大30 Pulse、总位移45 Pulse、速度100 Pulse/s、时长0.4–5秒、会话最长120秒/30条。示例是软件上限，**不是已认证物理安全范围**。

命令可进入 `ACCEPTED`、`SENT`、`STABLE`、`STOP_QUEUED`、`STOP_SENT`、`STOP_FAILED`、`FAILED`、`CANCELLED`。`STOP_SENT` 也仅证明停止帧完成写入，无法证明机械臂已物理停止；停止失败会锁存 `STOP_NOT_CONFIRMED_OPERATOR_REQUIRED` 并拒绝后续运动。接收后超过0.5秒未调度、反馈过期/中断、串口写入不确定、异常 Pulse 跳变、非目标关节意外变化、未到位超时、授权到期均关闭权限；运动中尽力在同一队列发送停止帧，不自动恢复或重试。完整事件写在仓库外 `general_motion_events.jsonl`，不记录 token。非目标关节与故障边界是研究保护，不能替代物理急停和现场监督。

## Feedback API

- `/idc_vla/real/raw_feedback`：原有约20 Hz 六路诊断原始报告，含逐路 Pulse、主机请求/回复时间、外层帧证据、有效性与序号。
- `/idc_vla/real/feedback/status`：约10 Hz，含采集器、读取 gate、运动权限、通用运动状态和故障。
- `/idc_vla/real/feedback/pulse_state`：新增约20 Hz `std_msgs/String` JSON 摘要：`valid`、顺序 `[1,2,3,4,5,10]`、六路 `raw_pulses`、逐路 `host_response_received_at_ns`、`sequence`、`gate_error`、`motion_fault`。无效时 Pulse 为 null，不用目标缓存补足。

上述时间是主机单调时钟，不是舵机内部采样时间；`source_type=unknown`、`physical_calibrated=false` 仍成立。`handeye_collect` 继续只读订阅原有 raw/status 并在 C 时检查稳定性、图像和 FK。`/controller_manager/servo_states` 是厂商目标缓存，不能替代此 API。

## 准备、启动与交互（只有取得本次开机现场批准后才执行驱动切换和运动）

先在 JetRover 核验 Git、USB 身份、唯一 RRC 打开者及 `start_app_node.service` 状态；**不可直接运行第二个驱动**。用[Stage 1 维护流程](STAGE1_USER_GUIDE.md)完成现场审核的单一拥有者切换，不能照抄历史 PID。批准前可做以下只读核验和冻结包准备；`approved_general_motion.json` 需结合现场机械限位重新审核，不能把示例文件视为最终物理边界：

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
  --general-motion-policy /home/ubuntu/zsy_projects/runtime/motion_api/approved_general_motion.json \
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

终端 A 输入 `P` 查看真实六路 Pulse；输入 `AUTH` 并填写现场授权记录与完整确认文本；`STEP 5`、`DUR 1.0` 后输入 `1+` 等小幅 Jog。`SET 1 <p1> 2 <p2> 3 <p3> 4 <p4> 5 <p5> 10 <p10>` 的六个数必须取自当前 `P`，仅将经审核的目标关节改动允许的幅度。每条指令都会显示 `ACCEPTED`、`SENT` 与最终 `STABLE` 或故障；再次 `P` 可看目标与真实反馈偏差。`STOP` 撤销授权并请求停止，`Q` 退出时撤销仍持有的授权。机械臂静止、反馈有效后，终端 B 输入 `C` 保存标定样本，`Q` 退出。现场急停优先于软件 STOP。

## 验证状态

纯软件限位、授权、到位、故障注入和历史 A/B 测试在 JetRover 上通过；隔离 ROS 域117与假串口联测通过；独立 overlay 增量编译通过。以上均不等于实机运动通过。正式运行前仍需审核实际 Pulse 边界和现场授权，随后再做一次小幅运动、真实反馈及 C 采样验收。
