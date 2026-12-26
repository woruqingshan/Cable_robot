# V4 · 离线复现

2026-12-27，基线 7067b745 + 本目录对应版本。Mac CPU，Python 3.9 兼容副本及模型路径见 [pilot](../PHASE20_PILOT.md)。标准环境用 Python 3.10+，NumPy、SciPy、PyYAML。仓库根执行。只读私有 D1 输入。各目录 README 给出模块，命令形式 python -m deployment.local.v4.splits。顺序 splits、figures、oracle、pairs、regions。先按 pilot 生成 pilot.json，或从 splits/matrix.csv 复原同一 H 表。将原始 phase16i_20261225/config.jsonl.gz 复制为 ../history.gz。../v4 为私有缓存目录，换模型或动作请用新副本。完整划分、逐构型明细与候选树由脚本落盘。仅脱敏汇总入库。时间为秒，CPU 多进程总时长为任务累计墙钟。

固定累计参考，5 mm / 0.10 rad。新数值实验无碰撞几何、真实相机更新、物理执行或任务验收。研究脚本不改变设备准入。
