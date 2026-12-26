# V4 · 离线复现

2026-12-27，基线 7067b745 + 本目录对应版本。Mac CPU，Python 3.9 兼容副本及模型路径见 [pilot](../PHASE20_PILOT.md)。标准环境用 Python 3.10+，NumPy、SciPy、PyYAML。仓库根执行。只读私有 D1 输入。各目录 README 给出模块，命令形式 python -m deployment.local.v4.splits。顺序 splits、figures、oracle、pairs、regions。先按 pilot 生成 pilot.json，或从 splits/matrix.csv 复原同一 H 表。将原始 phase16i_20261225/config.jsonl.gz 复制为 ../history.gz。../v4 为私有缓存目录，换模型或动作请用新副本。完整划分、逐构型明细与候选树由脚本落盘。仅脱敏汇总入库。时间为秒，CPU 多进程总时长为任务累计墙钟。

固定累计参考，5 mm / 0.10 rad。新数值实验无碰撞几何、真实相机更新、物理执行或任务验收。研究脚本不改变设备准入。

## 完整命令

预先设置 MODEL、VENDOR、HISTDIR（见 pilot）。统计和画图能直接读已归档 splits/matrix.csv；pairs 依赖完整 pilot.json，必须先执行上轮 phase20_pilot。输出目录使用独立开发副本。地区缓存按半径和行号命名，不跨版本复用。计时列重跑会变。

```bash
export PYTHONPATH="$PWD:$PWD/workspace_analysis/src:$PWD/workspace_analysis/tests:$PWD/cable_robot_vla"
python -m deployment.local.tests.phase20_pilot
for m in splits oracle pairs strata regions expand timing handoff; do
    python -m "deployment.local.v4.$m" || exit 1
done
python -m deployment.local.v4.handoff --stress
python -m deployment.local.v4.figures
python -m unittest deployment.local.tests.test_phase18e deployment.local.tests.test_phase19 deployment.local.tests.test_phase20 deployment.local.v4.test_v4
```

[划分](../PHASE20_M4_VALIDATION.md) · [Oracle](../PHASE21_ORACLE_ANALYSIS.md) · [构型](../PHASE21_CONFIGURATION_DECOUPLING.md) · [方向](../PHASE21_GENERALIZATION.md) · [候选](../PHASE21_CANDIDATE_EXPANSION.md) · [消融](../PHASE21_ALGORITHM_ABLATION.md) · [数据](../JETROVER_DATA_COLLECTION_SPEC.md) · [后训练](../STATE_POSTTRAINING_ROADMAP.md)
