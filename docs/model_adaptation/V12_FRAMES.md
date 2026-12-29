# V12 · 本体、参考系与夹爪

## 几何约定

采用列向量。T_A_B 把 B 系点变到 A 系，链式相乘。JetRover base_link 的 +X 向前、+Y 向左、+Z 向上。end_effector_link 的轴由当前 URDF FK 给出，末端本地单位轴在基座中是 R 的三列。名义末端不等于已测夹持中心。相机 optical 系 +X 向图右、+Y 向图下、+Z 沿成像前方。LIBERO world 是源仿真右手世界系，Z 向上，X/Y 是仿真场景的两条水平轴，不能由像素或模型输出反推它们在车上的朝向。

[源模型输入](03_Pi05_LIBERO_Official_Contract_R15.md)为世界位置 m、末端旋转向量 rad、双指滑动关节位置 m。四元数转换采用 SciPy xyzw，若取 MuJoCo 原生 wxyz 需先重排。旋转向量为轴乘角，跨 π 可能换支。模型输出为原生无量纲控制值，[原始控制契约](06_Training_Free_Retargeting_R2.md)规定先逐轴裁至 ±1，再分别乘 0.05 m 和 0.5 rad。空间增量左乘，非末端局部右乘。十步仅是当前观测下的预测，实际只发首步。

令 J 为名义 FK，B 为基座对齐，U 为工具变换。映射姿态 P=BJU。m 为 checkpoint 对应 q01、q99 中点，h 为 workspace_half_extent_m，S=(q99−q01)/(2h) 逐轴计算。J0 是 session_initial、fixed_reference 或 task_reference 给出的参考；L0 由 m 的位置和旋转向量构造。C 为配置的正规旋转，默认为单位阵。源码见 [settings.convert](../../deployment/local/e6/settings.py)、[inputs.inverse_step](../../deployment/local/e6/inputs.py)、[loop.adapt](../../deployment/local/e6/loop.py)。

|候选|State|Action 逆向处理|
|---|---|---|
|A|直接 J|源增量直用|
|B|R_B=C，p_B=p_L0−Cp_J0，U=I|旋回基座|
|C|位置 m+S⊙C(p_J−p_J0)，方向 CR_J|只旋回，未反缩放的对照|
|D|同 B，R_U=(CR_J0)ᵀR_L0|旋回并处理工具项|
|E|同 C|旋回及反缩放，默认基线|

对源平移 d、旋转向量 w，Q=Cᵀ Exp(w) C，l=R_J p_U，目标 R'=Q R_J，p'=p_J+Cᵀ(d⊘S)+l−Ql。A 取 C=I，非 E 取 S=1。这是模型控制约定和候选映射，非已标定的世界转换。默认工具平移为零，calibration 中 TCP 和插头项仅存测量资料，未混入历史 FK。V11 中心为服务进程首帧，V12 默认在每一运行首次采集时锁定，精确复用历史中心要显式传 fixed_reference。True 把归一化状态离散至 Token；False 不拼 State Token。两者都保留数据。服务保存词表索引与 mask。八维变化并不证明模型理解任务。

## 夹爪

车端原厂 servo_controller.yaml 的 r_joint 是 ID10，init 700、min 1000、max 0。原厂 track_and_grab.py 在抓取时由 200 到 600，释放回 200，支持 Pulse 增大闭合的推断。该示例不是当前机械安全范围。1208 读取 ID10 命令 5 的真实反馈，ServoManager 转发动作。项目 jet_manual.goal 的单独 SET 10 目标只允许 500–550 Pulse。当前开合极限、间距曲线和回差未实测，不把 489 当作标定端点。

[Panda XML](https://github.com/ARISE-Initiative/robosuite/blob/v1.4.1/robosuite/models/assets/grippers/panda_gripper.xml) 两滑轨分别为 [0,0.04] 和 [−0.04,0] m。[PandaGripper](https://github.com/ARISE-Initiative/robosuite/blob/v1.4.1/robosuite/models/grippers/panda_gripper.py) 用动作符号驱动开合。[OpenPI LiberoOutputs](https://github.com/Physical-Intelligence/openpi/blob/main/src/openpi/policies/libero_policy.py) 取前七维。正闭、负开、零保持，绝对幅度不等于指间距。未实现 continuous。

默认 calibrated=false，原始反馈上云，模型双指为零占位。测量两个安全端点的实际 Pulse 与内间距，另取中间点检查非线性，记录往返差。calibrated=true 后按 u=clip((p−p闭)/(p开−p闭),0,1) 映射为 [0.04u,−0.04u]，是相对开度假设。两端间距用于校验顺序，尚无实测毫米曲线。hold 不发 ID10。binary 把符号变为实测开闭端点，先完成五轴，再单独做一次夹爪动作并单列反馈；若目标相同则不发。端点超出既有手动窗口时拒绝真实 binary，不能扩大窗口来迁就演示值。仅软件检查，未实机验证。
