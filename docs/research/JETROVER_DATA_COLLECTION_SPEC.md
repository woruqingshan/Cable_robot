# JetRover 示范采集 v1

[离线转换](../../deployment/local/v4/episode.py) · [LeRobot v3](https://huggingface.co/docs/lerobot/en/lerobot-dataset-v3)

1. 一次连续示范一个 episode_id。固定工位、标定、URDF、时钟域、语言与采样频率；换安装或重启则新建。图像用原始私有引用与哈希，禁止进入公开库。保存原始请求、反馈、控制回显，转换只写新目录。
2. frame 复用 phase18e 和 D1 元数据。frame_index 连续，observation_id 唯一。environment_image / wrist_image 配 camera_timestamp，设备时钟与 host 接收时间分存。feedback_timestamp 为六路起止 ns；timestamp 取双图和反馈接收末时刻最大值（主机单调 ns），不是曝光时刻。接收跨度默认 50 ms，历史诊断 100 ms 单列。正式数据先验证设备时钟映射和曝光偏差。禁止未来帧替代当前图。
3. raw_pulse 为实测六路；joint_position、gripper_state 为映射角 rad，g 不是物理开度。joint_velocity 缺失为 null，若以后差分须另标估计。ee_position 与 ee_orientation 分别是 base_link 到 end_effector_link 的名义 FK 米和旋转向量 rad。tcp_pose 未标定为 null。保存 calibration_version、robot_model_version 和 source。Joint=[q1…q5,g]，Cartesian=[xyz,rotvec,g]，Hybrid=[q1…q5,xyz,rotvec,g]。只用训练组拟合统计，连续输入按模型契约做一次归一化，缺状态不填零。
4. command_action 为请求，executed_action 为经回显确认下发的五轴及夹爪绝对角设定值，measured_feedback 为随后传感器测量。action_timestamp 用主机单调 ns。按观测后且早于下一观测、满足实测时延预算的动作配对。无回显则留空。chunks 只取同 episode 内连续且全部有效的 n 帧，不跨终止或静默补齐。原始七维预测另存，勿混作专家示范。
5. language_instruction、task_stage（接近、对准、夹持、解锁、退出等）、terminal、task_success 分开；失败为终止且 success=false，未知为 null。人工复核完成条件，异常独立分组。按工位/安装/目标布局和同源示范 group 一起散列，预期 80/10/10，小样本显式检查非空与覆盖。严格隔离测试组。
6. training_row 是中间映射。LeRobot 导出需解析图像、统一 fps、映射连续整数 episode_index、相对秒时间戳及 task_index，逐帧写六维 action，由数据加载器生成窗口，校验 Parquet/视频/元数据。尚未写入正式 LeRobot 数据集。九条 D1 仅状态转换、零有效监督；合成 12 帧产生三个十步窗口。现场先静止同步记录，再经授权录 5–10 条独立示范检查标签。


### 2026-12-28 V8 现场补充

两次启动前后分别留取 10 组有效双相机、六路反馈与名义 FK，合计 40 组，80 张独立来源 RGB，私有文件已按清单哈希核对。场景分为首次低位、首次手动 B、重启后低位和显式启动 B 四个采集批次，主要覆盖低位与 B 两类姿态，不应拆成 40 个独立构型。同步依据为主机接收，最大跨度不超过 50 ms，设备曝光对齐未经验证。来源为 [V8 静态索引](../real_operation/experiments/phase16i7/v8/observations.json)，before、restart_start 无本轮动作目标，b_actual、reached 对应 Manual Teach B 五轴目标。未获 I7 位移样本。两次额外采集尝试因未收到完整反馈组终止，未计入。
