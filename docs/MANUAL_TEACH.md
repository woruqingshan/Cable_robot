# 1208 手动示教预演

在 JetRover 终端输入 `~/jet teach`。默认且当前唯一模式为只读。只复用已有增强驱动、ServoManager、六路实际反馈。不会启动 Board、旧 socket、完整 bringup 或 ROS 运动发布器。

- P、STATUS 读当前串口持有者、反馈年龄、Pulse、关节角、时长和步长。
- DUR 3、STEP 10 设置本次会话预演参数。PREVIEW JOG 1+、JOG 1-、SET 1 500 3 232 都只计算名义 FK、22 Pulse/s 速度上界和关节余量。未指定轴维持读数，拒绝夹爪和重复 ID。
- POSE SAVE TEST、POSE SHOW TEST、POSE LIST、POSE PREVIEW TEST 操作本机五轴快照。保存不表示通过了现场审核，禁止把快照视作无碰撞轨迹。
- AUTH 不授予运动，STOP 只锁住本预演，不会停止其他程序或硬件。Q 退出。

预演需要新鲜反馈和独占检查，不运行两分钟统计。正式运动仍走独立授权、原始反馈保护、控制回显和硬件停止流程。未来在独占锁、故障锁存、STOP、动态路径和独立实机验收完成前不开放手动发布。
