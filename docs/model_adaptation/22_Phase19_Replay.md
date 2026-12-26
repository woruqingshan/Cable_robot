# 1.9-A/B · 只读回放与模拟，2026-12-26

deployment.local.phase19.cycle 复用 D1 双图哈希、反馈时间和 observation_id。encode 注入 phase18e，infer 接受观测与未归一化状态，按 request_id 关联记录，retarget 选策略。固定 K=1/3/5/10 或 select(obs,plan)，不越过可行前缀。记录原动作、状态、选择的步、误差和失败。无可行步即退出。finished 提供任务终止判断。此模块不持有 ROS、网络或运动接口。

- replay：下一轮始终来自历史观测，不声称选定动作改变历史图像。python -m deployment.local.tests.phase19_replay 用 D1 的 A1、seed 7 三个真实记录、基线零状态、固定累计目标，K=1、3、5、10 的选择长度分别为 [1,1,1]、[3,3,3]、[5,5,4]、[5,5,4]。使用额外的 100 ms 接收跨度诊断窗，不作为现场许可。输入路径见 [pilot](../research/PHASE20_PILOT.md)。
- simulation：生成器接收选中前缀再返回下一观测。三轮标量反馈测试验证状态递推，非动力学仿真。验证前缀切换、任务终止、重复观测、非法模式和零步停止。与 E3 及 2.0 合计 9 项 unittest 通过。
- C 未运行。仍需实时双图与服务响应的新鲜度、任务版本、真实反馈、独立监督与现场授权。适配层的数值可行前缀不具备执行资格。不修改任何硬件停止门槛。
