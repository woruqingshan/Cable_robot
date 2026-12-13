# R3-B 2026-12-13

B1/B2-B为真实厂商运动学上的合成参考；B2-A为真实保存VLA输出配合显式反事实q0。模型、动作、场景真实性不能互换。原41组数据不可用，物理运动未运行，碰撞验收未通过。

- `b1_b2b/`：6个运动学正反例、18个任务配置、各4方法；原始数值驱动快照和SHA另存。
- `b2a/`：2真实动作×2反事实q0×2坐标模式×4方法；动作值、夹爪意图与冻结目标保存。
- `task_ablations.json`：自由接近固定约束与轴向松弛的独立消融。
- `*_collision.json`：原生MoveIt/FCL身份、每模式/每段采样统计及首个阻塞点；不是安全执行许可。
- `*_rviz_status.json`：真实渲染快照与输入绑定；修复进程组清理后确认无本轮进程遗留。
- `environment_audit.json` 与 `fk_validation.json`：挂载/资产/环境与独立FK证据。

完整报告在 `../../10_R3B_Real_Model_Workspace_Validation.md`。`numeric_driver_snapshot.py` 为实验时驱动，不是另一套FK。`plot_snapshot.py`保留本机绘图路径，用于溯源；通用数值复现使用仓库experiments入口。所有时序仅动作索引或可视化时间。
