# E3 · 离线 JetRover 状态表示

deployment.local.phase18e.encode_state(record,tr) 复用 D1 meta 与 Trajectory.q/fk，保留原 Pulse、夹爪弧度和接收时刻。task_state 为名义 base_link 到 end_effector_link，米与旋转向量弧度。baseline 八零，diagnostic 双指零，libero_proxy 须显式注入坐标及工具变换和两指映射。均交官方处理器归一化一次。未部署或修改协议。

D1 九条历史记录以全部反馈组结束与两图接收时间极差检验。50 ms 新诊断窗通过 6/9，100 ms 对照 9/9，范围 29.93–88.86 ms。不是曝光同步或真机准入。参考 FK 与记录矩阵最大元素差 4.45e−16 以内。缺 TCP、双指标定和有效内生条件化。python -m unittest deployment.local.tests.test_phase18e 三项通过。

V12 的持久参考、候选映射和真实夹爪接线见[更新说明](V12_FRAMES.md)。
