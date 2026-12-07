# IDC-VLA / Cable_robot

JetRover 在 IDC 受限空间执行 RJ45 网线插拔的研究仓库。论文原定方向为**任务条件末端位姿计算**与**工作空间约束下的 VLA 轨迹适配**；两项贡献尚待方法和实机实验验证。

## 三个核心入口

- [PROJECT_CONTEXT](docs/PROJECT_CONTEXT.md)：相对稳定的任务书目标、两项研究方向、目标架构和候选研究路线。
- [DEVELOPMENT_STATUS](docs/DEVELOPMENT_STATUS.md)：最新验收矩阵、实验结果、阻塞项及下一阶段优先级；旧增量记录按日期保留。
- [DEVELOPMENT_ENVIRONMENT](docs/DEVELOPMENT_ENVIRONMENT.md)：JetRover、ROS2、AutoDL、模型、目录及历史部署方式；连接地址和进程须现场核验。

## 当前边界（2026-12-07）

SmolVLA 与 π₀.₅ Base 均通过真实端云**诊断推理**，尚无已验证的 JetRover State/Action Adapter 或 VLA 执行。五自由度机械臂与六路真实舵机 Pulse 的独立研究路径已实机采集14张手眼样本；`T_link4_camera` 有[初版候选结果](docs/real_operation/calibration/HANDEYE_INITIAL_RESULT_20261202.md)，物理绝对精度未独立证明。当前厂商驱动和独立研究驱动不能分别同时占用 RRC 串口。已有 [workspace_analysis](workspace_analysis/README.md) 是 FK/IK、碰撞与规划研究基线，并非已验证的论文创新或真实任务安全证明。

下一步工程工作是把持续六路真实读回融入厂商**单一串口所有者**，保留原有机械臂与底盘控制并验收兼容性；离线研究优先考察公开数据与预训练 VLA 的跨本体状态/动作适配，JetRover 自身数据后训练为备选。视觉辅助拔网线专家程序随后作为确定性基线与候选采集工具。最终模型和算法方案尚未决定。

专项入口：[模型适配分析](docs/model_adaptation/02_SmolVLA_JetRover_Adaptation_Analysis.md)、[Stage 1 使用说明](docs/real_operation/STAGE1_USER_GUIDE.md)、[相机与标定](camera/README.md)、[云端 π₀.₅ 历史部署](deployment/cloud/PI05.md)。历史实验与失败证据保留原路径，不以旧 PID、端口或进程快照代替当前核验。
