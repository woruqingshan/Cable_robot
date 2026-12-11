# IDC-VLA / Cable_robot

JetRover 在 IDC 受限空间执行 RJ45 网线插拔的研究仓库。论文原定方向为**任务条件末端位姿计算**与**工作空间约束下的 VLA 轨迹适配**；两项贡献尚待方法和实机实验验证。

## 三个核心入口

- [PROJECT_CONTEXT](docs/PROJECT_CONTEXT.md)：相对稳定的任务书目标、两项研究方向、目标架构和候选研究路线。
- [DEVELOPMENT_STATUS](docs/DEVELOPMENT_STATUS.md)：最新验收矩阵、实验结果、阻塞项及下一阶段优先级；旧增量记录按日期保留。
- [DEVELOPMENT_ENVIRONMENT](docs/DEVELOPMENT_ENVIRONMENT.md)：JetRover、ROS2、AutoDL、模型、目录及历史部署方式；连接地址和进程须现场核验。

## 当前边界（2026-12-11）

π₀.₅-LIBERO 已完成真实 GPU 推理，返回完整 [10,7]。R1.7 支持可选双相机，但既有真实41组实验使用单腕图复制；R2 已完成真实厂商模型离线重定向及失败归因，R3-A 已完成合成整段 IK 和任务约束测试，真实41组重放及物理执行仍未完成。固定 LIBERO 配置不使用 State 数值条件化；真实反馈仍用于本地运动学。所有候选均不是可直接执行的轨迹。

厂商增强反馈候选历史上已验证臂/夹爪控制与读回共存，尚非永久开机部署。D405 有初版手眼候选，物理绝对精度未证明。2026-12-11 已完成本地双相机按需启动、诊断配对和只读网页验收；真实双图云端推理因 AutoDL 未开机仍为 NOT_RUN；具体验收见 [开发状态](docs/DEVELOPMENT_STATUS.md) 和 [双相机记录](docs/real_operation/DUAL_CAMERA_20261211.md)。研究方向仍优先探索冻结权重、免 JetRover 后训练的跨本体适配，自身示教和后训练为备选。

专项入口：[模型适配分析](docs/model_adaptation/02_SmolVLA_JetRover_Adaptation_Analysis.md)、[Stage 1 使用说明](docs/real_operation/STAGE1_USER_GUIDE.md)、[相机与标定](camera/README.md)、[云端 π₀.₅ 历史部署](deployment/cloud/PI05.md)。历史实验与失败证据保留原路径，不以旧 PID、端口或进程快照代替当前核验。
