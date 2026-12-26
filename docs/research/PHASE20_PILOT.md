# 2.0 A–C / 2.1-A · 离线探索，2026-12-26

[聚合与策略明细](phase20_summary.json) · [历史对照](../model_adaptation/17_Phase18D1_Configuration_Analysis.md)。仅位置 5 mm、姿态 0.10 rad、模型限位和 Pulse 编解码检查。无碰撞、动力学、真实设备限位或任务验收。

## 两种实验口径

1. 原 D1：phase18d.compare 对 config.jsonl.gz 270 条的八组统计与 comparison.json 一致。另从私有 rows.jsonl.gz 取三个时刻 A1–A9，检查 chunk 身份，复用 interpret_step、source_goal、source_faithful target_goal、ReferencePoseIK、ArmMap、strict。每步以连续解推进，与原配置相同。独立重算新旧 IK、严格取整、邻域三种前缀，与归档逐条 1620/1620 相同。旧/新严格十步 13/177，新邻域 188。这是数字动作层重放，不含重新推理或 RPC 验证。
2. 新 pilot 固定累计目标，绝不逐步重置。种子 26，在新构型各轴 ±18 Pulse 内含中心采 50 个合法构型。9 个动作见 phase20_pilot，重复同一相对动作得到 450 个配对案例，H 均值 6.958，127 完整，296 首次仅位置超差、15 位置与姿态同时超差、11 取整后 FK、1 编码失败。另固定中心第三条的绝对目标序列，50 个起点均 H=8。21 对起始 FK 距离 ≤5 mm 且角差 ≤0.10 rad，留出 H 平均绝对差 0.184，无任意冗余假设。未覆盖完整工作空间。

## 可操作性

M1 最小单侧关节余量除全行程；M2 数值位置 Jacobian 三奇异值之积；M3 基座 +X 投影速度范数（m/rad），不代表纯轴可达距离。M4 以另外两条动作的平均严格 H 为探针。初始两条、扩展四条留出动作均值在各起点相同，相关未定义。追加三条后，七条留出均值的 Spearman 分别 0.087、0.115、−0.062、0.781。探针按中位数分层，低组 6.82、高组 7.71 步。由观察后扩样得到，仅探索，同工位、有限种子和共享动作导致依赖。无因果排序，未测 State 交互。

## 有限前瞻

baseline 为最近取整与连续初值；local_optimal 枚举整数及单轴 ±1 邻域，按归一位置、角度误差及关节路径之和排序；joint_margin 减去十倍 M1；future_aware 优先最长可行前缀，再比贪心尾部累计代价。K 含当前步。候选策略从取整结果推进。对前两个起点各五条配对，六种方法逐条 H 一致，均值 6.6。局部最优与 K=3 的有效步平均位置偏差 1.615/1.590 mm，耗时合计 1.87/22.85 s（多进程各任务时间和）。无优势证据。下一步优先扩大临界可行候选、留出独立工位及方向，加入可信全臂几何。不要把前瞻窗口内的 H 当独立预测准确率。

## 复现

在仓库根，Python 3.10+，NumPy/SciPy/PyYAML，PYTHONPATH 含根、workspace_analysis/src、workspace_analysis/tests、cable_robot_vla。MODEL、VENDOR 分别指向哈希匹配的展开 URDF 和厂商 YAML。HISTDIR 含 d1/{meta.json,chunk0..2.json,rows.jsonl.gz}、phase18/response.json。新工作副本执行 python -m deployment.local.tests.phase20_replay 与 phase20_pilot，再 python -m deployment.local.phase20_summary docs/research --plot。中间 JSON 和 SVG 留本地。原始实验目录只读。

Mac 3.9、NumPy 1.26.4、SciPy 1.13.1，无 ROS/PyKDL。临时依赖副本延迟类型注解、去掉 dataclass slots、跳过未调用的 ROS 模型加载导入。未提交这些兼容改动。复用 tests/reference_fk 及厂商映射，离线设备范围 0–1000，URDF 限位另检。无真机下发。
