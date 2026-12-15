# IDC-VLA / Cable_robot

JetRover 在 IDC 受限空间执行 RJ45 网线插拔的研究仓库。论文原定方向为**任务条件末端位姿计算**与**工作空间约束下的 VLA 轨迹适配**；两项贡献尚待方法和实机实验验证。

## 项目入口

- [AGENTS.md](AGENTS.md) 记录开发流程、硬件操作边界和交付规范。
- [PROJECT_CONTEXT](docs/PROJECT_CONTEXT.md)：相对稳定的任务书目标、两项研究方向、目标架构和候选研究路线。
- [DEVELOPMENT_STATUS](docs/DEVELOPMENT_STATUS.md)：最新验收矩阵、实验结果、阻塞项及下一阶段优先级；旧增量记录按日期保留。
- [DEVELOPMENT_ENVIRONMENT](docs/DEVELOPMENT_ENVIRONMENT.md)：JetRover、ROS2、AutoDL、模型、目录及历史部署方式；连接地址和进程须现场核验。

## 专项导航

专项入口：[模型适配分析](docs/model_adaptation/02_SmolVLA_JetRover_Adaptation_Analysis.md)、[Stage 1 使用说明](docs/real_operation/STAGE1_USER_GUIDE.md)、[相机与标定](camera/README.md)、[云端 π₀.₅ 历史部署](deployment/cloud/PI05.md)。历史实验与失败证据保留原路径，不以旧 PID、端口或进程快照代替当前核验。

[真实操作报告](docs/real_operation/) · [动作适配与重定向](docs/model_adaptation/) · [工作空间分析](workspace_analysis/) · [机械臂控制](cable_robot_control/) · [VLA 客户端](cable_robot_vla/)
