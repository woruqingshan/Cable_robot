# Phase 1.8 · 从观测到策略评价

|阶段|依赖与验收|2026-12-24 结果|
|---|---|---|
|[A](13_Phase18_CPU_20261222.md)|独立双图、真实反馈、CPU 协议往返|基础通过，15 组采集、2 次 Mock|
|[B](14_Phase18B_Real_Dual_GPU.md)|冻结资产、GPU、回放一致，20 组实时双图返回有限动作|完成，原图 8 组、轻量 20 组，延迟不足以快速闭环|
|[C](15_Phase18C_Policy_Response.md)|固定噪声、重复基线、视觉语言状态对照、离线 IK|完成诊断，双图和语言有响应，状态无响应，完整 IK 0/28|
|D|固定 RJ45 工位、标定相机和工具，验证方向及接近路径|NOT_RUN，待工位和评价标准确定|

[环境恢复](../DEVELOPMENT_ENVIRONMENT.md) · [恢复脚本](../../deployment/cloud/scripts/pi05_env.sh) · [交互图，下载后打开](results/phase18bc/response.html)

版本管理以一个工作区提交，其他设备核对分支和本地修改后仅快进。真实执行须另行准入。
