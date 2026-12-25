# Phase 1.7-B · 联合外参工具 · 2026-12-25

T_A_B 将 B 中的点变换到 A，平移为米。令 X=T_base_env，Y=T_link4_tag，拟合 X T_env_tag = T_base_link4 Y。link4 来自真实 Pulse 的 KDL，Tag 来自 DaBai RGB 光学坐标。历史 2026-12-02 的 [T_link4_D405](experiments/phase17a/handeye.json) 从腕部彩色光学系到 link4，平移约 (−72.36,0.25,94.52) mm。它可用于估算相机扫掠，未核实当前安装复现性和相机至 Tag 的刚体关系，不作为 Y。D405 在 J5 之前。J5 不能提供所需独立旋转。

## 使用

加载与 jet 一致的车端工作区，运行只读 Tag 记录器，设置 TAG_RUN 为私有目录。保持相机和 Tag 固定，以实物序列号及本次固定安装标识区分会话。每个稳定构型调用一次，程序不产生动作。

    python3 -m deployment.local.phase17b_sample "$TAG_RUN/poses.json" "$SERIAL" "$SETUP_ID" CALIBRATION
    python3 -m deployment.local.phase17b_sample "$TAG_RUN/poses.json" "$SERIAL" "$SETUP_ID" VALIDATION
    python3 -m deployment.local.phase17b "$TAG_RUN/poses.json"

两行采样须使用不同姿态。相机、基座或标签移动后废止旧结果，新建安装 ID、采集目录和文件。记录分辨率、K、D、实测边长、时间、版本与单调时间配对。独立 Stream 获取三秒连续组，检查静止跨度，反馈与视觉最近时刻差 ≤100 ms，端点保留至少15帧。实际曝光时刻仍有不确定性。只输出诊断 JSON 与坐标 HTML，不自动部署。

训练至少6姿态，相对旋转向量矩阵第二奇异值门槛0.15 rad 为数值初筛。SO(3) 旋转向量与平移残差按0.01 rad、1 mm加权，soft-L1 优化后检查雅可比秩、奇异值和 MAD 离群。报告留出误差，不把训练残差当精度。合成非退化和退化测试通过。

## 现场

[8个评价端点](experiments/phase16i_20261225/samples.json) 均为 MOTION_EVALUATION。合并诊断奇异值约 0.323、0.133、0.000008 rad，姿态接近共面。不能复用为独立验证。新采样先遇到网页反馈不连续；改为独立订阅后，关节静止跨度超3 Pulse而被拒。没有真实标定集、留出集或有效外参。建议另采 J1 正负偏航与 J2/J3/J4 俯仰组合，包含交叉姿态和近远距离，另留至少3个独立姿态；需要事先审核路径。标定通过后才能比对同一 Tag 锚点，RJ45 TCP 还需测量夹持关系。
