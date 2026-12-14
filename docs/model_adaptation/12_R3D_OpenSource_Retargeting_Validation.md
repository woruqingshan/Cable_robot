# R3-D v2 — 开源优先的 VLA→JetRover 动作重定向验证

2026-12-14；分支 `feat/real-operation-pipeline`；开始时本地与fresh fetch的GitHub均为干净 `70355d23337f02da3ba4751cf3c62f683c0f777f`。本轮只本地软件开发，不要求AutoDL或JetRover在线。按用户最新约定，仅完成本地commit，push由用户执行。

## 1. 结论与范围

实际接入官方MoveIt KDL插件、官方TRAC-IK直接API、隔离Pink/Pinocchio Differential IK。完成4个已知有解正控制、2个局部姿态扰动、8个真实保存动作配置：9方法共126条标准记录；另24条多seed/预算诊断，未混入标准统计。109项定向回归通过，含旧R2/R3-A/B/C的96项。

四个正控制所有方法均严格/任务整段4/4；当前局部场景下建议未来普通Full-Pose IK优先交给MoveIt KDL，保留TRAC-IK可选后端、Pink差分任务IK候选。当前未替换正式R2/R3入口或默认执行链。六维参考到五自由度可行任务的适配仍需保留；通用数值IK、最小二乘、平滑正则和阶段流程不被称为原创算法。

真实VLA动作的严格/任务整段仍全部0/8；Position-only的成功不能替代任务姿态。碰撞仍为 `COLLISION_VALIDATION_DEFERRED`，实机为 `PHYSICAL_MOTION_NOT_RUN`；运动学通过不意味着真实RJ45成功。

## 2. S0/S1：技术来源、许可证和最小接入

| 模块 | 实际版本、身份与许可证 | 本轮使用/建议 |
|---|---|---|
| 厂商模型 + PyKDL FK | Orocos KDL1.5.1；核心LGPL-2.1-or-later，ROS vendor包装含Apache-2.0；厂商资源不新增复制或宣称统一开源许可 | 复用原model/ForwardKinematics作独立评价 |
| R2 IK | SciPy1.8.0 least_squares，BSD-3-Clause | 原实现冻结 |
| R3 Horizon/Stage | 既有SciPy整段最小二乘、连续/平滑和阶段任务残差 | 原实现冻结；保留研究基线 |
| Collision | 既有MoveIt2.5.9/FCL后端 | 不重写，不改ACM/门控，本轮暂缓验收 |
| VLA Adapter | 既有robosuite v1.4.1 OSC_POSE语义，MIT；保存动作的OpenPI框架身份c1e40ac…不变，官方OpenPI上游Apache-2.0 | 不重解释缩放/旋转顺序/夹爪，不运行模型 |
| MoveIt KDL | 2.5.9；Git tag提交85dd2cf47bc97613b3e7196eb618ba6a243e8d72；BSD-3-Clause | pluginlib加载官方KDLKinematicsPlugin |
| TRAC-IK | 官方rolling，2.2.0；8bb7afd440e4635601aa99a5920c0816ee5b595d；BSD-3-Clause；既有NLopt2.10.0 | 只编译独立trac_ik_lib，使用官方链式API/CartToJnt |
| Pink | pin-pink4.4.0，c14d0ae62f4fb744bbe84e35f9e16f1b680b20c0，Apache-2.0 | 官方FrameTask/solve_ik/Configuration积分 |
| Pinocchio | pin/libpinocchio3.9.0，tag对应ed3bb75ce96cf26e84aebd8b73785407950a0f1f，BSD-3-Clause | 全URDF固定基座加载、锁定非臂关节后的5DoF模型 |
| Pink QP依赖 | qpsolvers4.13.0 LGPLv3；quadprog0.1.13 GPLv2+ | 正式wheel/API使用；不把这些依赖误记成全部宽松许可，也不将其源码或二进制放入仓库 |
| MTC | Humble分支756634951326ae17ae099882f7110c6f1d0a98c0，0.1.3，BSD-3-Clause | 仅技术审计，未安装/运行任务 |

API/Commit/许可证/实际使用功能统一记录在 `workspace_analysis/config/r3d_technical_sources.json` 和[环境审计](results/r3d_20261214/audit/environment_audit.json)、[Pink包元数据](results/r3d_20261214/audit/pink_packages.json)。发行tag只作为上游源码参照，不冒称与发行二进制逐字节相同；实际二进制/动态库另存SHA。

本机MoveIt KDL已安装，未找到可复用的JetRover专用MoveIt配置。薄适配器生成仅含 `r3d_arm: base_link→r3d_tcp` 的最小SRDF，原joint1–5顺序及±2.09rad限位直接来自URDF；不加载move_group、控制器、轨迹执行或完整bringup。官方接口与插件机制见[MoveIt Humble Kinematics](https://moveit.picknik.ai/humble/doc/concepts/kinematics.html)。

本机APT缓存未给出TRAC-IK候选，不能据此断言所有Humble都无二进制。另发现登录shell自动加载已有Desktop overlay的TRAC-IK2.0.1，首次配置受其头文件/库影响。最终显式指定2.2.0的CMake目录和独立运行库前缀，验证实际进程映射的libtrac_ik.so与固定源码构建一致。没有重编或移除原overlay。官方[TRAC-IK源码](https://github.com/traclabs/trac_ik/tree/8bb7afd440e4635601aa99a5920c0816ee5b595d)与[Humble接入说明](https://moveit.picknik.ai/humble/doc/how_to_guides/trac_ik/trac_ik_tutorial.html)支持直接库/API路线；**本轮没有构建或验证2.2.0 MoveIt插件**，不能宣称该插件与本机API完全兼容。全模型的夹爪mimic在五关节臂链之外，不被加入IK规划组。

Pink使用独立Python3.10 venv，NumPy2.2.6/SciPy1.15.3与系统1.21.5/1.8.0分进程。初次解析选到URDFDOM6/TinyXML2 11，但Pinocchio3.9需要URDFDOM4及其TinyXML2 10 soname；按动态链接证据固定cmeel-urdfdom4.0.1、cmeel-tinyxml2 10.0.0后导入和FK正控制通过。没有修改系统ROS或Python包。NLopt默认组合构建为LGPL-2.1-or-later，去除Luksan可为MIT；本机既有库的构建开关/源码commit未恢复，未擅自标成MIT，见[官方许可说明](https://github.com/stevengj/nlopt/blob/v2.10.0/COPYING)。Pink完整Python依赖冻结于 `requirements-r3d-pink.lock`。官方[FrameTask](https://github.com/pink-kinematics/pink/blob/v4.4.0/pink/tasks/frame_task.py)支持位置/方向成本及各轴权重；本PoC只验证Full-Pose与Position-only，不将软方向权重等同于已实现有界插入轴、卡扣或阶段不等式。

MTC的ComputeIK可包装位姿候选，MoveRelative/CartesianPath可承担局部移动，Connect/PipelinePlanner可组织关节空间连接并保留stage失败诊断。它能接管未来阶段编排工程，但不能自动解决5DoF可达性、VLA语义或未可信的碰撞模型。依据[官方Humble教程](https://moveit.picknik.ai/humble/doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor.html)和[Humble源码](https://github.com/moveit/moveit_task_constructor/tree/756634951326ae17ae099882f7110c6f1d0a98c0)审计；本轮不引入完整MTC任务，不执行示例的运动部分。

## 3. 模型接入与统一接口

原厂12个Xacro/模型链和原FK不改。原展开URDF SHA为784cff668599bbbcf68b267420ad5a103eeb9d38f10f349c9f89c2409c931ae7，研究工具扩展为dce7b6bfa9da4ea403e63206dcf3356969dfbf6b27f9193e3cfe83f28a4dc587。这仍不是历史R2-E的47f65164展开文件，不宣称恢复了那个字节身份。

沿用R3-C的合成30mm轴向TCP和12×8×30mm工具box，`SYNTHETIC_UNCALIBRATED`。给外部IK额外附加纯固定r3d_tcp frame；逐元素断言原URDF内容未修改。Position-only也对真正TCP求解，而非用目标朝向反算EE位置后忽略实际TCP偏移。外部固定frame模型SHA为 `07ff37fa09c5fb564ae58cdad9def7e67a06994a4105e00f38d6271b98c35b87`。最小SRDF见[research_arm.srdf](results/r3d_20261214/research_arm.srdf)。不复制mesh、不修改system_source。

统一层为 `retargeting/external_ik.py`、`ik_comparison.py` 和小型C++ stdio桥，没有新的IK/轨迹优化算法。输入绑定模型SHA、q0、十个冻结目标、T_ee_tcp、base_link/r3d_tcp帧、原限位、显式stage规则和求解预算。目标复制校验，所有方法共享同一reference SHA，不向开源方法偷偷投影或更换目标。输出保留候选、原生状态/代码、失败信息、独立PyKDL位姿/误差、关节裕度、耗时和求解器身份。

三种模式有明确边界：Full-Pose优化完整姿态；Position-only只求位置；Task-constrained直接求声明的任务条件。本轮外部适配器只提供前两种，收到task_constrained原生模式明确拒绝，不伪造能力；任务必要条件在统一评价层独立检查。R3-C Stage保留原任务约束求解能力。

外部求解失败时保留上一个合法seed供诊断继续十步，标记SEED_FALLBACK_NO_SOLUTION，绝不当作原生求得的解。Pink保留已积分状态和驱动终止原因。R2只暴露原accepted而非独立优化终止码，继续记录UNKNOWN；R3保留原status/message/nfev。MoveIt/ TRAC原生失败本身不被标注成几何不可达。

## 4. 正前方标准场景与动作来源

底盘固定，无Navigation/Base Motion Planning。锚点q=[0,-.4,1.2,.7707963268,0]，port由厂商FK(TCP)构造，约[x=.2321,y=0,z=.3207]m，+Z插入、+X卡扣。保留原5阶段标签、5mm/0.10rad严格门槛及R3-C各阶段axis/lateral/latch/进展容差，没有重新扩大工作空间扫描。

四个 `KNOWN_FEASIBLE_SYNTHETIC_REFERENCE`：正前方轴向、位置与朝向一起随joint1小幅改变的可行局部yaw、同目标另一合法q0、带自由接近的已知FK路径。先由官方KDL生成关节见证，再以独立厂商PyKDL FK生成最终参考；40个位姿逐点验证严格/阶段条件均满足。标准求解器不读取见证作为seed。见证生成可能偏向该局部分支，因此4例不代表全工作空间统计。

另外两个 `PERTURBED_SYNTHETIC_REFERENCE`：同位置网口yaw偏转0.175rad；参考绕轴roll0.25rad与卡扣偏好冲突。它们是明确保留的失败/边界对照，不是已知可行案例。所有参数、目标、port、q0、tool、见证与哈希完整保存。

真实动作来自既有2个保存的π₀.₅-LIBERO [10,7]输出，每步六个OSC_POSE运动要求加gripper，不是七关节角。沿用原source_action解释和build_fixed_references；2个反事实q0×2坐标模式形成8输入，统一标记 `REAL_VLA_ACTION_COUNTERFACTUAL_Q0`。原始值及夹爪意图逐项验证保持不变，没有额外缩放或重排旋转。[Robosuite v1.4.1](https://github.com/ARISE-Initiative/robosuite/tree/v1.4.1)语义来源与保存动作的固定框架身份见现有R2/R1.7文档。

原匹配Observation、Source EE运动状态和JetRover q0不可恢复，源/目标映射I未标定，训练动作时间间隔UNKNOWN。沿用旧builder的理想跟踪递推是诊断假设，不是恢复真实源运动。历史输出确来自GPU推理，但第二路环境图含合成fixture，不是IDC任务理解证据。R3-D使用统一非恒等TCP和标准front port；不冒称其目标数值与旧R3-B/C的I工具或动作末点port完全相同。VLA任务stage全部显式合成，port不会从候选解或动作末点偷偷改变。

## 5. 标准对照、预算与性能

下表S=严格十步完整，T=任务必要条件完整，P=仅位置完整；均还要求该方法的原生/原accepted或Pink驱动收敛。纯几何标志和原生终止另外保留。P不是RJ45任务成功。

| 方法 | 已知有解 /4，S/T/P | 局部扰动 /2，S/T/P | 保存VLA /8，S/T/P |
|---|---:|---:|---:|
| R2 Weighted | 4/4/4 | 1/0/1 | 0/0/0 |
| R3 Horizon | 4/4/4 | 1/0/2 | 0/0/8 |
| R3-C Stage | 4/4/4 | 0/0/2 | 0/0/0 |
| MoveIt KDL Full | 4/4/4 | 1/0/1 | 0/0/0 |
| MoveIt KDL Position | 4/4/4 | 0/1/2 | 0/0/8 |
| TRAC-IK Full | 4/4/4 | 1/0/1 | 0/0/0 |
| TRAC-IK Position | 4/4/4 | 1/0/2 | 0/0/8 |
| Pink Full | 4/4/4 | 1/0/1 | 0/0/0 |
| Pink Position | 4/4/4 | 0/1/2 | 0/0/8 |

四个有见证案例均通过，说明外部实现可以承担这里的普通IK恢复。局部扰动中，Full-Pose的roll参考可严格跟踪却不满足latch；KDL/Pink Position-only有1例任务通过但严格姿态失败，说明两套标准确实不同。TRAC Position-only可能仍选择接近完整参考的解，不保证自动选择任务等效姿态。VLA中多个Position-only方法8/8位置完整，所有方法S/T仍0/8；不能据此断言VLA策略本身无效，也不能将位置通过升级成任务通过。

原R2 max_nfev150，R3 max_nfev120；原权重、入口和阈值不改。KDL原生max_solver_iterations500、epsilon1e-5、每目标timeout0.05s、不接受approximate solution；TRAC Speed、epsilon1e-5、每目标0.05s，Position-only用API原生旋转bounds表达宽松方向。其原生收敛门槛比独立5mm/0.10rad更严，不应将原生失败次数直接当同等门槛的性能差异。

Pink为逐目标Differential IK：官方FrameTask位置cost200、方向cost10（Position-only为0），gain0.5、lm_damping1e-6，quadprog、默认配置/速度限位；每目标最多80次积分，0.05s合作式wall预算。dt=.05只用于数值积分，与训练动作周期无关。其public solve_ik返回速度/异常，没有完整位姿求解器终止码；DRIVER_GEOMETRIC_CONVERGENCE/预算耗尽明确属于本研究迭代驱动，不伪装成Pink原生整段success。它不是50维Horizon求解器，比较的是完成同一十步目标后的最终路径。

| 方法（4个正控制） | API/native CPU mean/P95 ms | Adapter wall mean ms |
|---|---:|---:|
| R2 Weighted | 49.080/51.372 | 49.091 |
| R3 Horizon | 334.472/354.405 | 334.485 |
| R3-C Stage | 2382.926/4507.768 | 2383.043 |
| MoveIt KDL Full | 0.502/0.548 | 7.494 |
| MoveIt KDL Position | 0.706/1.350 | 10.877 |
| TRAC-IK Full | 4.082/5.541 | 12.394 |
| TRAC-IK Position | 3.276/3.564 | 9.382 |
| Pink Full | 15.660/22.821 | 26.825 |
| Pink Position | 17.015/22.768 | 29.410 |

单调用者、BLAS/OMP单线程、仅4例，P95为探索性样本分位，不是实时承诺或普遍速度排名。native CPU统计TRAC两个线程，故其失败时CPU可能大于wall；Python baseline是现有API整体计算CPU。Adapter wall包含外部10次IPC、原生调用和每步PyKDL核对，统一最终评价及进程/模型初始化不计入。两类耗时边界不同，不能把native/API CPU比值冒称纯算法加速比。

这些正控制未显示当前Horizon的平滑性足以抵消成本：四例max|d²q|均值，KDL Full约0.257、Horizon约0.249rad/index²，差异很小；R2约0.224。它们不是物理加速度，不能外推所有任务。保留Horizon研究入口，后续仅在明确需要跨步耦合且有收益证据时使用。

多seed与预算诊断只对两个指定案例、三个外部Full-Pose后端进行：标准/alternative seed，0.05/0.2s，共24条。已知可行案例12/12完整通过，固定位置yaw冲突12/12均失败。见完整JSON的diagnostics；没有将诊断额外预算或有利seed计入标准表。随机重启/线程竞赛不保证逐次关节值完全相同，本轮保存实际候选而不声称位级确定性。

![严格、任务与位置判据](results/r3d_20261214/acceptance.png)

![计算边界与成本](results/r3d_20261214/costs.png)

## 6. 五自由度失败归因与独立复核

不能仅凭NO_IK_SOLUTION声称不可达。本轮对单个front_axis_perturbation得到额外几何证据：当前关节2–4轴平行Y，所有后续平移沿局部Z，joint5仅Z-roll，轴向TCP使位置与工具Z轴落在同一竖直径向平面。代码先核验全部这些结构条件；非轴向工具或不同模型不适用。

Alignment目标距joint1轴的水平半径约0.206944m。保持位置误差≤5mm最多改变平面方位asin(.005/.206944)=0.0241635rad，目标轴方位偏差0.175rad，因此轴误差下界约 **0.150837rad >0.10rad**。这证明在该名义模型/工具和该目标下，位置与插入轴要求不兼容；严格完整姿态也不能通过。不是对任意真实夹持工具、任意网口的不可达结论。结构推导还由64个独立PyKDL FK状态验证共面残差≤2.78e-17m；随机检查是辅助，不替代结构证明。

相比之下，位置与朝向一起由FK构造的非零局部yaw正控制全部通过，不能说“五自由度只允许yaw=0”。核心是目标的相对几何兼容性。roll0.25案例的0.15rad latch容差和0.10rad严格参考容差几乎恰好压在交界，缺少稳健余量；Stage的轻微latch越界仍按原阈值拒绝，不靠放宽容差制造通过。

| 失败类别 | 本轮可确认的范围 |
|---|---|
| Full-pose/task几何不兼容 | 仅上述受结构保护的局部yaw案例有独立下界证明 |
| Task-essential failure | 保存各步axis/lateral/latch/轴向进展失败；与strict分开 |
| Solver non-convergence | 保留原生代码、R3预算及Pink驱动原因；不自动等价不可达 |
| Joint-limit conflict | 输入和候选限位均核验；不能仅由当前失败推断限位是原因，未证明的标UNKNOWN |
| Reference-frame uncertainty | VLA source→target映射、真实TCP与port标定未恢复 |
| Unknown source motion state | VLA匹配q0和Source EE轨迹缺失，反事实/理想跟踪假设明确 |
| Training-time action interval | UNKNOWN，不能生成有物理时间意义的控制轨迹 |

独立重新FK1500位姿（126标准+24诊断），已存残差最大差0；原生与PyKDL最大矩阵差2.22e-16，40个见证位姿验收通过；原始动作逐项保持。详见[verification.json](results/r3d_20261214/verification.json)、[完整JSON gzip](results/r3d_20261214/experiment.json.gz)、[指标CSV](results/r3d_20261214/metrics.csv)、[摘要](results/r3d_20261214/summary.json)。冻结源码哈希见[frozen_baselines.json](results/r3d_20261214/audit/frozen_baselines.json)。

## 7. RViz、测试和生命周期

复用R3-B/C的rviz函数，只增加可选九色、图例高度和Alignment/Insertion处的参考/实际TCP +Z插入轴与+X卡扣箭头；旧调用默认不变。显示原始参考路径、全部方法候选、阶段和失败点，循环动画明确标记当前方法。只有隔离域97/98的研究JointState/Marker和robot_state_publisher，不向控制器发送JointTrajectory。

正控制与真实保存动作两组实际截图均发布超过100帧，截图辅助器正常退出。模型、参考SHA、方法与动作来源附provenance。播放时间只作显示；失败后保留的seed候选不是可执行轨迹。当前柜/面板只是合成背景，未以视觉显示冒充碰撞通过。

![正前方FK见证轨迹](results/r3d_20261214/rviz_known/rviz.png)

![真实保存动作，反事实q0](results/r3d_20261214/rviz_vla/rviz.png)

109项定向回归=旧96+新13，覆盖外部FK非恒等TCP、三个后端、Position-only分离、原生失败不伪造成功、模型/帧/限位拒绝、错误输入恢复与几何推导guard。实际日志见[full_regression.log](results/r3d_20261214/full_regression.log)。独立build入口也已在第二个新runtime构建并通过实际TRAC-IK Known-FK成功，不只提供未运行脚本。本轮自有IK/Pink/RViz/RSP进程最终为0，无永久服务、无系统包替换或开机修改。退出窗口/Ctrl-C释放自有进程组；重启后重新source ROS及独立路径，按需回放，无自动恢复。

## 8. 选型与迁移决策

| 对象 | 本轮决策与依据 |
|---|---|
| 普通Full-Pose IK未来默认候选 | **MoveIt KDL**。已安装Humble插件，4/4正控制、不同seed也通过，独立FK一致，局部调用成本低；限本轮前方区域，必须继续独立任务评价 |
| TRAC-IK | 保留可选后端；本轮未显示比KDL更高的通过率，增加独立库/线程成本；不因名气替换，也不证明其在其他场景无优势 |
| Pink | 保留独立差分IK PoC；实际加载/FK/限位/多步积分验证成功。完整阶段bounds与任务轴表达尚需专门接入，不能把FrameTask权重等同于硬约束；额外依赖和许可证记录完整 |
| R2自定义数值IK | 冻结基线；新普通IK功能优先调用上游，不再扩展重复实现 |
| Horizon IK | 保留研究对照；只有跨步连续/平滑/任务耦合产生可测收益才考虑作为默认，当前结果不支持替换KDL为复杂整段优化 |
| Stage-aware | 优先保留任务几何、schedule和独立验收，现求解器冻结对照；未来可将工程执行交给成熟框架，任务必要约束不删除 |
| MTC | 后续可信碰撞/标定后值得引入阶段连接和失败诊断；本轮仅审计，无系统重构 |

真正应保留的研究层是VLA Action Contract、source/target帧适配、RJ45任务几何、哪些姿态分量必须保持、5DoF可行性与独立评价。后续研究重点是：完整姿态不可行时，怎样在明确任务容差下保留插入轴、卡扣、横向与行程条件，并如实拒绝仍不可行的动作；不是重新发明KDL或QP。

## 9. 可复现运行、剩余验收与Git

从正式仓库根目录运行；先具备已核验的ROS Humble/PyKDL/xacro/MoveIt、NLopt开发库及R3-B独立Pydantic/厂商资源前缀。本轮NLopt2.10.0来自既有/usr/local安装，未重新安装；缺失时应先在独立前缀审计依赖，不盲目升级系统。把以下占位符替换为本机路径，所有输出使用新目录。

```bash
R3D_RUNTIME=/tmp/r3d_runtime_new
mkdir -p "$R3D_RUNTIME/upstream"
git clone --depth 1 -b rolling https://github.com/traclabs/trac_ik.git "$R3D_RUNTIME/upstream/trac_ik"
git -C "$R3D_RUNTIME/upstream/trac_ik" fetch --depth 1 origin 8bb7afd440e4635601aa99a5920c0816ee5b595d
git -C "$R3D_RUNTIME/upstream/trac_ik" switch --detach FETCH_HEAD
bash workspace_analysis/experiments/build_r3d_ik.sh "$R3D_RUNTIME/upstream/trac_ik" "$R3D_RUNTIME"
# 可选Pink，始终独立venv
python3 -m venv "$R3D_RUNTIME/pink_venv"
"$R3D_RUNTIME/pink_venv/bin/python" -m pip install --only-binary=:all: -r workspace_analysis/experiments/requirements-r3d-pink.lock

source /opt/ros/humble/setup.bash
export AMENT_PREFIX_PATH="<VENDOR_RESOURCE_PREFIX>:$R3D_RUNTIME/trac_overlay:/opt/ros/humble"
export PYTHONPATH="<ISOLATED_PYTHON>:$PWD/workspace_analysis/src:$PWD/vla_protocol/src:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
R3D_OUT=/tmp/r3d_results_new
python3 workspace_analysis/experiments/run_r3d_comparison.py \
 --backend "$R3D_RUNTIME/bridge_build/r3d_ik_bridge" --trac-prefix "$R3D_RUNTIME/trac_overlay" \
 --pink-python "$R3D_RUNTIME/pink_venv/bin/python" --output-dir "$R3D_OUT/main" --diagnostics
python3 workspace_analysis/experiments/analyze_r3d_results.py --experiment "$R3D_OUT/main/experiment.json" --output-dir "$R3D_OUT/analysis"
python3 workspace_analysis/experiments/plot_r3d_results.py --experiment "$R3D_OUT/main/experiment.json" --output-dir "$R3D_OUT/plots"
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97 python3 workspace_analysis/experiments/view_r3d.py \
 --experiment "$R3D_OUT/main/experiment.json" --case front_free_approach_known_fk --output-dir "$R3D_OUT/rviz"
```

不提供Pink参数时运行KDL/TRAC及冻结基线。运行全回归前设置R3D_BACKEND、R3D_TRAC_PREFIX、R3D_PINK_PYTHON和原C1_BACKEND；测试模块为test_model_fk、test_r2_retargeting、test_r3a_horizon、test_r3a_task_constraints、test_r3b_vendor、test_r3c_stage、test_r3d_upstream，标记core或integration。未提供真实外部运行时会明确BLOCKED，不能以只有PyKDL FK冒充外部IK完成。

公开证据仅脱敏环境路径/主机标识，数值、原始动作及验收保持；私有原始与公开文件双哈希见[manifest.json](results/r3d_20261214/manifest.json)。真实TCP/port/夹持、关节标定、同步源状态/原41组、连续路径碰撞、实体反馈与接触力学仍未验收。下一阶段先恢复动作上下文与任务标定，并利用上述名义几何约束设计合理参考；不自动启动Gazebo相机闭环、GPU服务或实体运动。

本地源码、上游版本、实际编译二进制和运行输入身份分别记录。最终commit SHA由交付final_git_state.json及git log -1核对；用户负责push，本轮不尝试GitHub写入，也不把AutoDL旧HEAD当成已同步。
