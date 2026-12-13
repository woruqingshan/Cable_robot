# R3-C — 碰撞模型审核与阶段条件化离线重定向

2026-12-13；正式分支 `feat/real-operation-pipeline`，冻结基线 `d2384d35cdb9f8a00aa952a4b98bae4179f3a7f0`。本轮已经实现、运行并复核；仅限 OFFLINE / SIMULATION。

## 1. 结论与状态边界

96项定向测试和真实MoveIt/FCL原生回归通过。真实厂商名义运动学、独立五阶段十步优化和RViz对照可复现。**没有取得厂商全臂碰撞通过，也没有证明Stage-aware全面优于既有算法。**

- `REAL_VENDOR_MODEL_SOFTWARE_PASS`：沿用厂商Xacro、PyKDL及原FK；未重写运动学。
- `STAGE_AWARE_SYNTHETIC_TASK_PASS`：仅指明确列出的运动学候选和软件正例；不包括碰撞安全、实机或真实RJ45任务。
- `COLLISION_MODEL_REVIEWED_FIXED_SUBSET_ONLY`：只重新核验原有5对固定装配，整体仍为 `model_only_partial`，不能宣称完整 `COLLISION_MODEL_REVIEWED`。
- `COLLISION_CHECK_NOT_PASSED`：全部563条候选均未取得厂商模型的碰撞验收。`COLLISION_CHECK_PASS` 未取得。
- `DEFERRED_DATA_UNAVAILABLE`：原41组R2-E原始数据仍未恢复。
- `PHYSICAL_MOTION_NOT_RUN`：没有连接JetRover、启动bringup/init_pose、发送控制轨迹或运行GPU任务。

## 2. C0：三端与基线冻结

开始时本地/GitHub/AutoDL均为d2384d35，工作区干净；双方fresh fetch成功。没有强制覆盖修改。AutoDL SSH成功；持久化链接解析至真实数据挂载，findmnt为AutoFS/fuse.autofs，200G总量、36G已用、165G可用。Base/LIBERO的小型_METADATA分别21402/23493字节，可实际读取；未重新下载或读取整套权重。现有r3a-cpu可用而无PyKDL，pi05虚拟环境缺失；未据此宣称GPU推理环境就绪。

原R3-B85项测试通过；新目录重跑96条B1/B2-B方法记录、32条真实VLA重放记录及两组原生碰撞诊断。与已发布R3-B的验收标签、关节候选和碰撞计数完全一致，最大关节差0。18组任务四基线严格整段3/2/6/6，真实动作四基线0/8。源码/模型/输出冻结见 [C0](results/r3c_20261213/c0/freeze_manifest.json) 与 [对比](results/r3c_20261213/c0/baseline_comparison.json)。原实验目录未覆盖。

12个Xacro与历史指纹一致，24个原厂collision mesh与历史model_assets哈希一致。本地展开URDF `784cff668599bbbcf68b267420ad5a103eeb9d38f10f349c9f89c2409c931ae7`，并非历史R2-E的47f65164；字节来源/序列化差异未完全消除，不冒称同一展开文件。添加合成工具后的研究模型为 `dce7b6bfa9da4ea403e63206dcf3356969dfbf6b27f9193e3cfe83f28a4dc587`，原厂元素逐个保持不变。

## 3. C1：碰撞Pair与ACM

`audit_r3c_collision.py` 使用seed20261213：256随机全关节构型，加关节/夹爪定向扫掠，共316状态。原始与审核语义在同一原生会话查询，没有截断pair列表。共观察163个不同的自碰撞/环境pair，记录状态索引、代表q/夹爪、接触点、URDF joint path、是否相邻、是否仅固定链以及有限样本频率。频率不被当成装配许可。

| 允许的固定装配pair | 几何/装配依据 | 范围 |
|---|---|---|
| back_shell_black_link / back_shell_green_link | 原有reviewed SRDF；当前相同源/mesh；固定关节链 | 模型内部固定装配 |
| back_shell_green_link / base_link | 同上 | 同上 |
| gripper_link / link5 | 同上 | 同上；不包含夹爪活动连杆 |
| link1 / servo_link1 | 同上 | 同上 |
| link4 / servo_link2 | 同上 | 同上 |

相对变换最大变化3.33e-16；任意源指纹不符、活动joint被加入路径或pair集合改变均拒绝。没有新增广泛邻接豁免，没有修改原厂mesh/URDF，没有豁免环境碰撞。这是原有5对许可在当前模型的重新绑定，**不构成新硬件装配批准**。

原始自碰撞316/316，审核后仍316/316，环境29/316；差别只在明确列出的固定pair，不产生安全成功率提升。link2/link3为282/316，随构型变化且包含运动关节；不自动豁免。底壳/link1、夹爪活动机构、工具/面板等仍检查。lidar_link原厂缺collision几何，覆盖不完整也保留为限制。

原生反例：折叠q=[-0.4011065945,-0.7532392526,-2.0163139724,0.2322389345,-1.6330168755]时，非相邻的底部黑壳/gripper_link相交，穿透约0.183mm，仍为blocking；它在名义锚点不发生。该反例证实检测器没有因ACM掩盖运动相交，不能单凭mesh推断真实接触力。

独立原生primitive夹具还验证：已知固定重叠的豁免、明显运动自碰撞、环境障碍、无障碍清晰弧线、端点无碰撞而中间插值碰撞。**清晰弧线是合成检测器正控制，不是厂商全臂安全轨迹。** 原始/审核pair表与所有状态见 [pair表](results/r3c_20261213/collision/pair_table.csv)、[完整审核gzip](results/r3c_20261213/collision/pair_audit.json.gz)、[语义配置](results/r3c_20261213/collision/semantic_payload.json)。无法确认的pair保持 `UNRESOLVED_COLLISION_PAIR`。

## 4. C2：显式工具与分阶段模块

独立模块 `retargeting/stage_constraints.py`、`stage_ik.py`；原R2、horizon_ik.py与task_constraints.py均未改变。参考目标在入口复制、校验并设为只读，始终为[10,4,4]；优化50个变量输出[10,5]，保留关节硬边界。约束为软残差，独立验收逐项拒绝，不能以优化器success代替任务通过。

新工具/网口场景统一标记 `SYNTHETIC_UNCALIBRATED`：T_ee_tcp沿EE-z平移30mm，工具box12×8×30mm，仅附加研究link与固定joint。插入轴为port-z、卡扣参考port-x，完整矩阵、目标和q0逐案保存。预插入20mm、插入12mm、退出40mm是研究参数，不是实测RJ45规格。原R3-B/VLA重放保留原先I工具变换，以维持历史条件；不称其物理真实。

| 阶段/动作索引（0起） | 激活约束 | 合成范围 |
|---|---|---|
| Approach 0–1 | 参考位姿、连续/平滑目标、关节硬限位；不强制中心线 | 位置独立验收仍5mm |
| Pre-insertion 2–3 | axis、latch、姿态松弛、轴向范围 | 0.25rad/0.35rad；轴向[-60,14]mm |
| Alignment 4 | 加lateral；严格axis/latch | 0.10rad/5mm/0.15rad；[-5,5]mm |
| Insertion 5–6 | 同上加正向进展 | [-2,14]mm；每步至少+1mm |
| Retraction 7–9 | 同上加反向进展 | [-45,14]mm；每步至少-1mm |

有界轴向姿态松弛0.30rad。schedule、有效项和权重来自独立JSON；标签全部是显式合成配置，真实保存VLA动作也没有自动阶段识别。严格完整姿态判据始终另报5mm/0.10rad。方向检查以相邻端点相对port轴进展为准，插值另做axis/lateral/latch筛查，不是连续接触规划。

求解器不包含碰撞优化：候选生成后使用真实MoveIt/FCL全臂检查拒绝。不能据此声称Approach已实现障碍规避或其他阶段具有碰撞安全保证。

## 5. C3：预定义输入、统计与失败

共111输入×5主方法=555记录，加4个预先选定配置×2消融=8，总563。输入覆盖18历史任务、8真实保存VLA配置、75全因子网格、6自由接近、2姿态冲突、2额外机柜障碍。网格为5距离偏移[-.04,-.02,0,.04,.08]m ×5yaw[-.35,-.175,0,.175,.35]rad ×3合法q0（near、joint3_limit、alternative）。全部输入、参考哈希和失败均保留，无仅选成功样本。

下表每格为 **严格整段 / 阶段整段**。整段还要求求解器/原R2逐步验收通过；不包含碰撞安全。阶段逐步几何与预算失败另报。

| 输入组 | 分母 | R2 weighted | R2 position | R3 horizon | R3 fixed | R3-C stage |
|---|---:|---:|---:|---:|---:|---:|
| r3b18 | 18 | 3 / 3 | 2 / 2 | 6 / 6 | 6 / 6 | 6 / 6 |
| tool_grid75 | 75 | 8 / 8 | 4 / 4 | 15 / 15 | 10 / 15 | 13 / 13 |
| mixed6 | 6 | 2 / 2 | 1 / 1 | 3 / 3 | 0 / 0 | 3 / 3 |
| roll2 | 2 | 1 / 0 | 0 / 1 | 2 / 0 | 0 / 2 | 0 / 0 |
| obstacle2 | 2 | 2 / 1 | 1 / 2 | 2 / 1 | 0 / 1 | 1 / 1 |
| real_vla | 8 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |

自由接近组中Stage3/6，固定任务0/6；Horizon同为3/6，不能把相对固定任务的改善归为对Horizon的提升。75组Stage几何阶段通过15，但2次优化未成功，正式阶段完整仅13；固定任务完整15。Stage预算29/75，固定36/75，仍大量耗尽。原18组Stage9/18预算耗尽，固定8/18，不能宣称普遍改善。

roll25_near中Stage Alignment卡扣角0.150519rad，略超0.15，正确拒绝；固定任务通过阶段但完整姿态失败。这表明软惩罚允许微小越界，需要独立硬验收和后续数值处理，不能偷偷放宽阈值。

| 方法（75组） | 最大位置误差的均值 mm | 平均位置误差的均值 mm | 最大姿态误差的均值 rad | 平均姿态误差的均值 rad | 最小关节裕度 rad | CPU mean/P95 s | 预算耗尽 |
|---|---:|---:|---:|---:|---:|---:|---:|
| R2_weighted | 19.436 | 15.320 | 0.1654 | 0.1504 | 0.65 | 0.065/0.072 | 未暴露 |
| R2_position_only | 4.187 | 1.107 | 0.3206 | 0.2849 | 0.443 | 0.054/0.061 | 未暴露 |
| R3_horizon | 0.222 | 0.151 | 0.2695 | 0.2277 | 0.698 | 0.449/0.582 | 0/75 |
| R3_task | 2.553 | 1.896 | 0.2585 | 0.2253 | 0.701 | 7.221/9.408 | 36/75 |
| R3C_stage | 2.545 | 1.129 | 0.2695 | 0.2228 | 0.698 | 4.046/5.238 | 29/75 |

各阶段逐步通过分母如下（纯几何约束，不要求整段优化成功）：

| 方法（75组） | Approach /150步 | Pre-insertion /150步 | Alignment /75步 | Insertion /150步 | Retraction /225步 |
|---|---:|---:|---:|---:|---:|
| R2_weighted | 23 | 30 | 15 | 30 | 45 |
| R2_position_only | 133 | 68 | 5 | 8 | 14 |
| R3_horizon | 150 | 90 | 15 | 30 | 45 |
| R3_task | 132 | 90 | 15 | 30 | 45 |
| R3C_stage | 150 | 90 | 15 | 30 | 45 |

R2原API未独立暴露终止原因或预算信息；其budget计数0仅表示没有可统计的显式budget事件，不代表已证实未耗尽，故上表标记未暴露。每条记录还保存axis/lateral/latch误差、最大/平均位姿误差、最小关节裕度、max|dq|、max|d²q|、求解状态/nfev、预算及CPU/wall；见 [指标CSV](results/r3c_20261213/metrics.csv) 与 [完整数值gzip](results/r3c_20261213/experiment.json.gz)。关节连续性度量是离散差分，训练动作时间间隔未知，不能转换为真实速度/加速度。

碰撞包含q0到第一点及所有点间插值，新扩展采样单关节最大0.04rad；C0原配置0.02rad不变。原生/PyKDL位姿核对误差<1e-8。所有环境相交均阻塞，没有以“有意插入接触”绕过面板。有限采样不是连续路径证明；即便采样无碰撞，当前模型覆盖/语义仍不足以验收。

### 5.1 消融与权重混杂

四个预定义消融输入为自由接近near、网格zero/zero near、网格zero/0.175 near、roll25 near。无松弛使用1e-9rad近零界限（验收excess epsilon仍1e-6）；残差归一化固定0.30rad，避免改变尺度伪造贡献。有界松弛独立阶段完整2/4，近零松弛按自身阈值0/4。无松弛在标准松弛判据下2/4、严格姿态3/4，不能拿宽松判据冒充消融自身通过。结果只覆盖四个诊断配置，不作总体统计推断。

Sequential vs Horizon同时存在目标权重差异。额外matched-R2 Horizon使用orientation_weight8、continuity0.4、smooth0，与R2标准化位置/.005、姿态/.10、关节步/.10后的比例对齐；四例严格3/4、阶段2/4，与默认Horizon相同，没有显示这四例的验收提升。联合优化与Sequential的变量耦合仍不同。原始各baseline权重及阈值从未更改。ACM对照仅是评价模型变化，不算算法提升。详见 [消融JSON](results/r3c_20261213/ablations.json)。

### 5.2 性能定位与等价优化

原固定任务困难案例max_nfev120耗尽；cProfile15.802s含显著分析开销，不与原均值直接比较。1974次residual（SciPy nfev不包括全部差分调用）、103次approx_derivative；measure_task19750次、validate_transform80985次，累计9.267/9.114s，调用栈重叠，不能相加为占比。

R3-C仅缓存已校验port/tool不变量；独立验收仍调用原measure_task。度量数值差0；真实模型两案例各3次交替cache开关，q最大差0、nfev和验收相同；axial CPU约0.750→0.416s，自由接近0.835→0.463s（约44%减少）。R3-A源码未改。这是实现成本证据，Stage vs Fixed耗时还含不同目标/迭代，不能全归给新算法。75网格CPU均值/P95见上表；原18/真实VLA的四基线复用本轮C0重算，CPU缺失为null、wall保留原记录；不假装为隔离CPU基准。三worker、BLAS单线程，P95仅探索性，不宣称实时。

### 5.3 独立复核与统计修正

独立重新FK5630位姿，最大位姿残差差0；重算222次R2候选最大关节差0，主要strict/stage标签全相同。初版辅助fixed_task_passed_steps误用了分阶段容差，现用原固定TaskGeometry重新统计。**没有修改已优化解/主要通过率，也没有覆盖原始run**。原始数值SHA为539fcd13f3a165f259f7cdcf8b0ac6736ed107d7bc8508e915b7628e6c9e987e，原始runner源码快照随证据保存；正式指标以独立analysis输出为准。公开结果仅脱敏环境标识，私有/公开文件双哈希见 [manifest](results/r3c_20261213/manifest.json)。

## 6. 真实VLA与C4可视化

真实保存动作仍是2原始[10,7]输出×2反事实q0×2坐标模式=8输入。动作来源是真实历史模型输出，q0没有对应原始同步实测状态；不得称为原样实机重放。阶段标签和port均合成；source-faithful/identity映射假设保留原R3-B记录。所有主方法严格/阶段整段0/8，未恢复41组数据，不说明VLA理解IDC/RJ45任务。

复用 `inspect_r3b_simulation.rviz`，仅加可选TCP、第五颜色、阶段边界、严格/阶段失败点与实际Native环境接触点。每次动画轮换显示五种候选，JointState/Marker限本地回环隔离ROS域；没有向控制器发送JointTrajectory。接触点是跨轨迹采样集合，不表示当前动画帧实时接触；自碰撞pair另见数值表。实际截图各发布超过100帧，进程组正常退出，附provenance。播放间隔仅显示时间。

![合成任务五方法](results/r3c_20261213/rviz_mixed/rviz.png)

![真实保存VLA，反事实q0与合成阶段](results/r3c_20261213/rviz_vla/rviz.png)

![分组严格与阶段对照](results/r3c_20261213/comparison.png)

![75网格阶段完整分布](results/r3c_20261213/workspace_grid.png)

## 7. 可复现入口

保持本地R3-B已验证Humble/PyKDL/xacro/MoveIt环境；用R3-B run_r3b_local.sh或已有独立ament前缀加载原厂description，PYTHONPATH加workspace_analysis/src、vla_protocol/src与缺失时的独立Pydantic目录。无需安装新包。以下从仓库根目录执行，变量指向本机真实路径，OUT必须为新目录。

```bash
source /opt/ros/humble/setup.bash
export AMENT_PREFIX_PATH="<RUNTIME>/prefix:$AMENT_PREFIX_PATH"
export PYTHONPATH="<ISOLATED_PYTHON>:$PWD/workspace_analysis/src:$PWD/vla_protocol/src:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export C1_BACKEND="$PWD/workspace_analysis/results/c3/assembly_build_20261104/build/collision_backend"
# 若已有二进制不可用，按workspace_analysis/cpp/collision_backend在独立目录构建，记录新身份。
export OUT=/tmp/r3c_fresh_run
mkdir -p "$OUT"

python3 -m pytest -q -p no:cacheprovider -m 'core or integration'  workspace_analysis/tests/test_model_fk.py workspace_analysis/tests/test_r2_retargeting.py  workspace_analysis/tests/test_r3a_horizon.py workspace_analysis/tests/test_r3a_task_constraints.py  workspace_analysis/tests/test_r3b_vendor.py workspace_analysis/tests/test_r3c_stage.py

python3 workspace_analysis/experiments/audit_r3c_collision.py --backend "$C1_BACKEND" --output-dir "$OUT/collision"
# 复用冻结的C0数值；无需重跑VLA或GPU
mkdir -p "$OUT/c0/vendor" "$OUT/c0/vla"
gzip -dc docs/model_adaptation/results/r3c_20261213/c0/vendor/experiment.json.gz > "$OUT/c0/vendor/experiment.json"
gzip -dc docs/model_adaptation/results/r3c_20261213/c0/vla/experiment.json.gz > "$OUT/c0/vla/experiment.json"
python3 workspace_analysis/experiments/run_r3c_comparison.py --baseline-dir "$OUT/c0" --output-dir "$OUT/raw" --backend "$C1_BACKEND" --workers 3
python3 workspace_analysis/experiments/analyze_r3c.py --experiment "$OUT/raw/experiment.json" --output-dir "$OUT/analysis"
python3 workspace_analysis/experiments/profile_r3c.py --output-dir "$OUT/profile"

# 不加snapshot-executable时打开普通RViz；Ctrl-C清理所属进程组
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=94 python3 workspace_analysis/experiments/view_r3c.py  --experiment "$OUT/raw/experiment.json" --case free_approach_y+0.000_near --output-dir "$OUT/rviz"
```

若仅查看已发布结果，将experiment.json.gz展开到一个新目录，并将同级scenes目录复制过去；保持scene/model哈希核对。真实动作选择case `vla_dual_offline_fixture_synthetic_ready_source_faithful`。各入口拒绝覆盖已存在输出目录。性能结果会随机器/负载变化；重复运行应核对输入/模型哈希和数值判据，不要求时间或JSON序列化字节完全一致。

## 8. 剩余阻塞与下一阶段

先根据厂商CAD/实物结构审查link2/link3、活动夹爪、底盘/运动件及传感器覆盖；实测TCP、插头、网口帧和关节/夹爪映射，恢复原41组同步记录与历史展开URDF。当前没有可宣称安全的厂商无障碍完整轨迹；合成检测正例不能替代这些工作。

阶段优化下一步应研究边界内点裕量或约束优化，定位微小latch越界及初始化/局部极小；保持既有阈值、报告求解失败，并把碰撞约束真正接入后再评价障碍绕行。扩大姿态松弛消融前先固定真实任务容差，不把当前4例推广为一般结论。

Gazebo仍只规划：先无相机的轨迹/反馈仿真（需补厂商缺失的world/controller接口、核对Humble/Fortress），再在独立阶段加入模拟相机、VLA在线闭环。两者均未启动；真实RJ45接触/卡扣/力学与真实机器人运动须另行验收，不因当前RViz成功而提前执行。
