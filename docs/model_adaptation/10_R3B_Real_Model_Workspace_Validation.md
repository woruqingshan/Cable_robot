# R3-B — 真实厂商模型、VLA 动作重放与合成任务空间验证

日期：2026-12-13（Asia/Shanghai）。开发分支：`feat/real-operation-pipeline`。

本轮完成 B0、B1、B2-A/B、B3 的离线研发、数值实验、RViz 显示及 MoveIt/FCL 诊断。**真实厂商运动学通过软件验证；没有任何轨迹取得碰撞安全验收，也没有物理执行。** R2/R3-A 生产基线、云端权重和 `/v1/infer` 门控均未修改。

## 1. 版本接管与执行边界

| 端 | B0 前 | fetch / 安全同步后 |
| --- | --- | --- |
| 本地 `/home/siyuen/Desktop/code/cable_robot/cable_vla_robot` | `feat/smolvla-gpu-inference`，`3e275193f95363170686439b1822a2b95a8efc88`；领先旧远端 5 次提交 | 已 fetch 所有远端分支，切换跟踪正式分支，`ac8716f6e643e26c29d88cc2dc1753a9e999e095` |
| GitHub `woruqingshan/Cable_robot` | 已知参考值不是同步依据 | 实际 fetch 确认为 `ac8716f6e643e26c29d88cc2dc1753a9e999e095` |
| AutoDL `/root/autodl-tmp/idc-vla/Cable_robot` | 干净正式分支，`9c3142354730b88d531ae763dca880e6d5f73944` | behind 3 / ahead 0，`merge --ff-only` 后同为 `ac8716f6…` |

用户后续要求直接在现有本地正式分支继续，已经照做。早期独立检查副本不参与交付。原未跟踪 `docs/develop/` 与 `workspace_analysis/results.zip` 移到本次聊天 `work/pre_r3b_untracked/`，没有提交或删除；旧分支及其提交保留。没有 hard reset、clean 或 force push。首次本地未发布提交为 `23a451e80b00a0349fe289e11bccbbf7aff78212`，增量 bundle 保留。终端HTTPS缺写入认证、SSH密钥未获GitHub接受，改用已授权GitHub连接发布字节相同的Git tree；连接创建的正式提交元数据可与本地初始提交不同。后续以正式分支提交同步，不改代码内容。最终交付提交由本报告所在 Git commit 标识，三端最终完整 SHA 写入交付回执 `outputs/final_git_state.json`，不以实验时的 HEAD 冒充交付 HEAD。

JetRover 实体未连接。没有启动厂商 bringup、`init_pose`、控制器或 GPU 推理；未发布 `JointTrajectory`。所有候选均研究专用，不是执行授权。

## 2. AutoDL 身份、挂载和资产

SSH `root@connect.bjb1.seetacloud.com:46118` 成功。当前主机 `autodl-container-qhgr6l7cf6-20ef0485` 与 R3-A 记录一致；不能套用 R2-D 的 RTX 5090 / 22541 环境。Ubuntu 22.04.5，内核 5.15.0-78，Python 3.12.3。`nvidia-smi` 实测 RTX 4080、驱动 580.105.08、32760 MiB、占用 0 MiB、无计算进程；这些是工具快照。

`/root/autodl-fs` 为软链 `../../autodl-fs/data`，实际 `/autodl-fs/data`。`findmnt` 为 `AutoFS:fsbjbthird810312` / `fuse.autofs`，`df` 显示 200G、已用 36G、可用 165G、18%。已结合软链解析、真实挂载、文件系统及可读取的历史资产确认，未创建同名空目录。

| 资产 | 结果 |
| --- | --- |
| `models/pi05_libero` | 16 个非 cache 文件，总大小 12,439,085,481 bytes；所有文件至多读取前 4096 bytes，共 48,706 bytes 的抽样读取成功 |
| LIBERO `params/_METADATA` | 23,493 bytes，另完整解析小型 JSON；SHA256 `303a4e354814928e1d29b75e310f2c1ac7e7e29b62f48395b631045ca1cffc73`，与保存动作的 checkpoint 身份一致 |
| LIBERO `assets/physical-intelligence/libero/norm_stats.json` | 1,914 bytes，可读且 JSON 合法 |
| `models/pi05_base` | 29 文件，总大小 12,441,749,581 bytes；抽样可读；小型 `_METADATA` JSON 合法 |
| `models/smolvla_base` | 10 个非 cache 文件，总大小 914,741,027 bytes；抽样可读 |
| 固定 OpenPI | `/root/autodl-fs/idc-vla/third_party/openpi-RLT`，干净 `c1e40ac360185778c98cf20da2820e22d2d415e7` |
| `venvs/pi05` | **缺失**，未重装；不能称 VLA 推理运行环境已就绪 |
| `venvs/r3a-cpu` | 可用：Python 3.12.3、NumPy 2.2.6、SciPy 1.15.3、Pydantic 2.11.7、pytest 8.3.5；没有 PyKDL |
| 8005 / 8006 | `ss` 未安装，改用 `/proc/net/tcp{,6}` 检查，均无监听 |

完整权重没有被遍历读取、加载、下载或改写；抽样可读及元数据一致**不等于完整权重逐字节校验通过**。本次遍历的是目录项/文件元数据，不是全量 12GB 权重内容。

R3-A 两个模块及报告仍在。当前实例与本地均未找到原始 41 组 Observation / Action / Shadow；本地旧 results.zip 索引也未发现相关条目。原始路径在未参与本轮的 JetRover 上，未为取数据而连接它。保留 `DEFERRED_DATA_UNAVAILABLE`，不重放或冒称复现历史 6/41。

## 3. 本地真实厂商模型与 B1

本地 Ubuntu 22.04.5 / x86_64 / ROS Humble；PyKDL、xacro 2.1.1、urdf_parser_py、NumPy 1.21.5、SciPy 1.8.0、RViz、MoveIt 2 已存在。仅补齐缺失的 Pydantic 2.11.7 及依赖到聊天 `work/r3b-python/`；未升级系统 NumPy/SciPy 或重装 ROS。软件包、路径与版本在 [environment_audit.json](results/r3b_20261213/environment_audit.json)。

读取原 `system_source/simulations/jetrover_description`，以聊天目录中的独立 ament 索引和软链绑定它，不修改或复制厂商源码。复用 `workspace_analysis.robot.model.load_model` 和 `ForwardKinematics`；无第二套生产 FK/IK。

- 主文件 `urdf/jetrover.xacro`；显式 `MACHINE_TYPE=JetRover_Mecanum`、`LIDAR_TYPE=A1`。
- `base_link → end_effector_link`，顺序 `joint1…joint5`，五关节限位均 ±2.09 rad。夹爪 `r_joint=0`，mimic 由模型解析。
- 当前展开 SHA256 `784cff668599bbbcf68b267420ad5a103eeb9d38f10f349c9f89c2409c931ae7`，**不等于** R2-E 的 `47f65164…`。12 个 Xacro 输入文件的 SHA 全部与 R2-D 已保存清单相同，历史 q0 的 FK 最大元素差 `1.11e-16`。
- 展开文本的 xacro 自动生成注释包含本机绝对路径；仅替换该路径后仍未恢复历史字节哈希。历史展开原文件不可用，序列化差异尚未完全定位，因此不宣称字节相同。相同输入清单、相同配置、独立 FK 及历史位姿复算支持本轮名义运动学验证。
- 100 个固定种子 `20261213` 的合法关节向量，与已有测试专用 ElementTree/NumPy 参考 FK 对照：最大位置差 `1.694e-16 m`，最大旋转差 `4.065e-16 rad`。
- EE 零位位置约 `[0.02513281, 0, 0.50461190] m`；`link4` 零位 z 约 `0.37012857 m`，两者是不同末端帧。

B1 六条十步参考包括 zero、known FK path、near-limit FK、zigzag、far unreachable、orientation conflict。四种方法均对四个正例严格通过 10/10，对两个反例严格拒绝；共 24 条方法/场景记录。FK、限位、夹爪/mimic、R2/R3 与新增集成测试合计 **85 passed**。状态 `REAL_VENDOR_MODEL_SOFTWARE_PASS`；不是物理标定结论。

## 4. B2-A — REAL_VLA_ACTION_REPLAY

输入为仓库已有 [R1.7 动作导出](results/r17_r2_action_export.json) 的两组真实 π₀.₅-LIBERO `[10,7]` GPU 输出。导出指向历史完整记录 SHA `002f44c4…`；完整云端记录当前不可用，只能基于已归档导出及其身份校验。单腕组使用真实历史 D405 图；`dual_offline_fixture` 的第二张图是合成反色夹具，不能称真实双相机或 IDC 感知。

原始对应 q0 没有恢复。选用：①人工 `synthetic_ready`；②另一场 R2-D 的 `historical_r2d_unmatched`。后者确实来自历史记录，但**不对应本次保存动作的原始观测**。两者均标记 `COUNTERFACTUAL`，代码拒绝将 `matches_action_observation` 改成 true。原动作值、策略身份及十步夹爪意图完整保留。

显式配置见 [r3b_replay.json](../../workspace_analysis/config/r3b_replay.json)：`T_ee_tcp=I`，基座变换单位阵，源初始位姿取所选 q0 的 FK，均未标定。2 动作 × 2 q0 × `source_faithful/tool_local` = 8 输入；每个输入比较四种方法。相同冻结参考目标供 R2 Sequential 和 R3 使用。R2 为诊断而继续计算拒绝后的步骤，并报告首个失败；这些后缀不是被执行或被原 early-stop pipeline 接受的轨迹。

| 方法 | 严格完成 / 8 | 严格位姿通过步 / 80 | 整段平均耗时 s |
| --- | ---: | ---: | ---: |
| R2 Weighted | 0 | 0 | 0.110 |
| R2 Position-only | 0 | 0 | 0.067 |
| R3 Horizon | 0 | 2 | 1.616 |
| R3 Task | 0 | 0 | 3.952 |

在单位映射且源初始位姿等于目标FK的假设下，两种坐标模式的冻结参考退化为等价；8配置不能当8个独立动作。任务约束整段均 0/8。R3 Task 的网口仅是置于参考终点的**独立合成诊断假设**，并非 VLA 识别出的 RJ45；本轮没有证明 VLA 理解 IDC 或网线。另用生产FK独立复算并保存[参考与实现末端路径](results/r3b_20261213/b2a/realized_paths.json)；32条轨迹/320个位姿的残差复核差为0。保存 [候选、原始动作与完整参考](results/r3b_20261213/b2a/experiment.json)、[逐例指标](results/r3b_20261213/b2a/metrics.csv)、[摘要](results/r3b_20261213/b2a/summary.json)。

## 5. B2-B — SYNTHETIC_TASK_REFERENCE

真实名义运动学 + 合成场景/工具/目标，完全独立于 B2-A。基准构型 `[0,-0.4,1.2,0.7707963268,0] rad` 的 EE +Z 为名义水平插入轴；TCP=EE=插头尖端仅为合成假设。以其 FK 构造网口，+X 为卡扣方向。

十步阶段 `Approach×2 → Pre-insertion×2 → Alignment → Insertion×2 → Retraction×3`；沿轴距离 `[-40,-30,-20,-10,0,6,12,4,-20,-40] mm`。12 mm 不是测量的 RJ45 插入规格。网口沿名义轴平移 -40/0/+80 mm、世界 Z 朝向 -0.35/0/+0.35 rad，两个初始构型（near、joint3 近上限），共 18 配置 × 4 方法 = 72 条。

| 方法 | 严格完整 / 18 | 任务完整 / 18 | 仅几何位置完整 / 18 | 平均 / P95 s |
| --- | ---: | ---: | ---: | ---: |
| R2 Weighted | 3 | 3 | 3 | 0.065 / 0.080 |
| R2 Position-only | 2 | 2 | 12 | 0.052 / 0.059 |
| R3 Horizon | 6 | 6 | 18 | 0.473 / 0.620 |
| R3 Task | 6 | 6 | 10 | 6.653 / 10.377 |

原 5 mm / 0.10 rad 不变。任务轴 0.10 rad、横向 5 mm、卡扣 0.15 rad、轴向姿态松弛 0.30 rad 另行验收；严格完整要求求解接受和全部十步严格通过。R2 API 不单独暴露优化终止码，保存逐步 accepted；不能将缺失终止信息伪造成已知。R3 Task 8/18 耗尽 120 次预算。耗时为单次探索性 CPU 测量，不是实时性能承诺。

本次 R3 通过的六个配置全部 yaw=0（3 距离 × 2 q0）。±20.1° 均未严格完整通过；五自由度臂的位置与可选朝向存在耦合。**可建议的仅是已采样、对正朝向的运动学候选点**，不能外推成连续安全工作区域。R2/R3 目标权重及整段求解方式不同，这个小网格不单独证明算法优越或论文创新。

各步位置/姿态、任务分量、首个失败、关节裕度、最大一步/二阶差与候选全在 [experiment.json](results/r3b_20261213/b1_b2b/experiment.json) 和 [CSV](results/r3b_20261213/b1_b2b/metrics.csv)。[参考和实现末端路径](results/r3b_20261213/b1_b2b/realized_paths.json)另存，96条轨迹/960个位姿的残差复核差为0。差分单位为 rad/index 与 rad/index²，不是物理速度/加速度。阶段与帧均合成；未放宽验收阈值或改变 R3-A 基线。

![对照图](results/r3b_20261213/comparison.png)

### 固定任务约束与姿态松弛消融

单独 [r3b_task_ablations.py](../../workspace_analysis/experiments/r3b_task_ablations.py) 生成可达的自由接近段，再接入轴向参考。R3 Horizon 严格通过 10/10、固定任务约束通过 7/10；R3 Task 全程约束后严格 8/10、任务仍 7/10。参考接近段由 FK 生成，失败说明“每一步都贴近固定网口轴/横向容差”的条件会排除自由接近，不是机械臂 FK 错误。

另一组参考绕轴旋转 0.25 rad；允许松弛 0.001/0.30/0.60 rad 时，任务通过步为 0/10、10/10、10/10，严格位姿通过步分别 10/10、0/10、0/10。松弛只是改变任务允许范围，不能冒充严格位姿改善。数据在 [task_ablations.json](results/r3b_20261213/task_ablations.json)。阶段条件化优化器本轮**未实现**；后续应单独模块化并做同输入消融，不改变当前基线。

## 6. B3 — RViz 与 MoveIt/FCL

RViz 复用已有 Marker 转换与真实厂商 mesh、robot_state_publisher；私有回环域 91。显示四种候选、白色参考路径/目标、插入轴、预插入参考点、红色失败点及合成机柜/面板。VLA夹爪意图仅独立保存，显示夹爪固定r_joint=0，不把原始夹爪通道当作本体指令。动画 JointState 只进 `/r3b/joint_states`，不是控制命令；播放间隔仅为可视化时间。

真实 VLA 与合成任务均已实际渲染、保存原生截图。回放退出检查发现 `ros2 run` 父进程退出会遗留发布子进程，已修复为 `start_new_session` + 仅清理本轮进程组；精确清理本轮残留，重跑后确认 **0 个本轮 RViz/模型发布进程遗留**。关闭窗口或 Ctrl-C 会释放本轮资源，无永久服务或开机配置。

![真实 VLA 候选重放](results/r3b_20261213/real_vla_rviz.png)

MoveIt/FCL 使用既有后端（已核对 SHA256 `f371ce85b75c4b24dc1e1d64254a70c57304d90c8ba21909b491911f89403670`），没有重编/改动原厂模型。原生正反碰撞、无效身份、clearance 和 ACM 恢复回归通过。Planning Scene 加载三片机柜板和带 30×20 mm 合成开口的四片面板。R3 Task 使用 +Z 插入；既有 Scene schema 固定 -Z 插入，因此对 Scene 子网口帧显式加 Rx(pi)，保持世界插入方向相同；集成测试覆盖此转换。

每条路径包括 q0 到首点及点间插值，单关节采样步长不超过 0.02 rad。独立 MoveIt/PyKDL FK 最大差 `5.55e-17`。夹爪 r_joint=0，限位在每个采样点检查；无全局关闭碰撞或安装未经审核 ACM。

| 案例 | 方法顺序 Weighted / Position / Horizon / Task | 采样点 | 自碰撞 mesh 相交点 | 环境相交点 |
| --- | --- | --- | --- | --- |
| yaw=0、distance=0、near 合成任务 | 四种方法 | 52 / 53 / 53 / 53 | 52 / 53 / 53 / 53 | 18 / 18 / 19 / 19 |
| 双图历史动作、synthetic_ready、source-faithful | 四种方法 | 124 / 98 / 140 / 130 | 124 / 98 / 140 / 130 | 8 / 47 / 40 / 38 |

原始 mesh 存在相邻/装配内部重叠（如 gripper/link5、指节、机壳），不能直接当物理危险程度或全局不可行证明；需要独立审核装配语义。环境相交包括夹爪指节与面板。插头/线缆及实际 TCP 未建模，**没有可被审核为“有意 RJ45 接触”的碰撞对**；因此所有环境交叠仍是阻塞，不把它们自动豁免。

LiDAR 无 collision geometry，插头/线缆未建模，0.02 rad 离散采样也不是连续碰撞证明。结论是 `SOFTWARE_PASS` 的诊断链路，**`COLLISION_CHECK_PASS: NOT_PASSED`**。结果分别见 [合成任务碰撞](results/r3b_20261213/synthetic_task_collision.json)、[真实动作碰撞](results/r3b_20261213/real_vla_replay_collision.json)。不能因 B2 通过就执行这些轨迹。

## 7. B4 — 仅 Gazebo 可行性审计

`system_source/simulations/` 当前只有 description：Xacro、visual/collision mesh、RViz/robot_description launch，可复用几何；未找到 world/SDF、Gazebo 插件、ros2_control/transmission 或仿真执行/反馈接口。`robot_description.launch.py` 的 `/controller_manager/joint_states` 订阅不是 Gazebo 控制插件。未启动任何厂商完整 launch。

本地已有 `ign gazebo 6.16.0`（Gazebo Fortress）、ros-humble-ros-ign-gazebo/bridge，`gz` 命令缺失。Humble/Fortress 属于 [Gazebo 官方推荐组合](https://gazebosim.org/docs/fortress/ros_installation/)，无须仅为当前任务迁移或安装新 Gazebo。

下一阶段先在独立仿真 overlay 验证无相机的关节执行与真实仿真反馈（隔离接口、惯量、重力、限位及插值），前提是模型装配/碰撞语义得到核验；第二阶段再接模拟相机、独立云端接口与 VLA 在线闭环。RJ45 接触力学不在当前已验证范围。本轮 Gazebo `NOT_RUN`，到 B1–B3 诊断交付即停止。

## 8. 可复现入口

本机已核实路径与命令（输出目录必须是新的，避免覆盖证据）：

```bash
cd /home/siyuen/Desktop/code/cable_robot/cable_vla_robot
source /opt/ros/humble/setup.bash
export AMENT_PREFIX_PATH="/home/siyuen/Documents/Codex/2026-12-13/xia/work/vendor_prefix:$AMENT_PREFIX_PATH"
export PYTHONPATH="/home/siyuen/Documents/Codex/2026-12-13/xia/work/r3b-python:$PWD/workspace_analysis/src:$PWD/vla_protocol/src:$PYTHONPATH"

# 真实 VLA 保存动作重放，不需要 GPU/相机
python3 workspace_analysis/experiments/replay_r3b_vla.py --output-dir /tmp/r3b_new_vla_replay

# 从已提交数值结果直接打开 RViz；默认保持到窗口关闭
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91 \
python3 workspace_analysis/experiments/inspect_r3b_simulation.py rviz \
  --experiment docs/model_adaptation/results/r3b_20261213/b2a/experiment.json \
  --case vla_dual_offline_fixture_synthetic_ready_source_faithful \
  --output-dir /tmp/r3b_new_rviz_view

# 相同案例的全臂采样碰撞诊断
python3 workspace_analysis/experiments/inspect_r3b_simulation.py collision \
  --experiment docs/model_adaptation/results/r3b_20261213/b2a/experiment.json \
  --case vla_dual_offline_fixture_synthetic_ready_source_faithful \
  --output-dir /tmp/r3b_new_collision \
  --backend workspace_analysis/results/c3/assembly_build_20261104/build/collision_backend

# 全部定向测试：85 项（包含 100 个随机 FK 样本）
python3 -m pytest -q -p no:cacheprovider -m 'core or integration' \
  workspace_analysis/tests/test_model_fk.py workspace_analysis/tests/test_r2_retargeting.py \
  workspace_analysis/tests/test_r3a_horizon.py workspace_analysis/tests/test_r3a_task_constraints.py \
  workspace_analysis/tests/test_r3b_vendor.py
```

其他干净 Ubuntu 机器先加载本机 ROS Humble；PyKDL、xacro、urdf_parser_py、SciPy、RViz/MoveIt 为系统前提。仅在缺 Pydantic 时按 `requirements-r3b-extra.txt` 装到独立 target/venv，并保留系统 PyKDL 可导入。`bash workspace_analysis/experiments/run_r3b_local.sh SYSTEM_SOURCE RUNTIME_DIR FRESH_OUTPUT_DIR` 建独立 ament 软链并运行 B1/B2-B。然后使用其 `RUNTIME_DIR/prefix` 及明确 PYTHONPATH。若没有既有碰撞二进制，使用仓库 `workspace_analysis/cpp/collision_backend` 的 CMake 源码在独立 runtime 构建，不复制历史二进制冒充当前构建。RViz 截图辅助器同样复用 `workspace_analysis/repro/rviz_snapshot`，普通可视化入口直接调用已安装 rviz2。

重启后必须重新 source ROS、设置 ament/PYTHONPATH；回放进程不会自动恢复，不添加启动服务。AutoDL 的持久化、GPU、环境和 Git 使用前仍需再次核验。源码 HEAD、已编译二进制、模型文件及进程加载版本分开记录；本轮原有二进制为复用，不宣称新编译。

## 9. 验收与未解决项

- `SOFTWARE_PASS`：85 项 Python 定向测试；既有原生 MoveIt/FCL 正反回归；源码格式检查。
- `REAL_VENDOR_MODEL_SOFTWARE_PASS`：真实 Xacro/PyKDL、FK 对照、限位、受控 IK 正反例。
- `REAL_VLA_ACTION_REPLAY`：真实保存动作已处理，8 输入 × 4 方法；q0 全部反事实，严格整段通过为 0。
- `SYNTHETIC_TASK_REFERENCE / SYNTHETIC_SCENE_PASS_WITH_LIMITATIONS`：18 组任务网格与 5 组消融、明确拒绝及小范围运动学候选。
- `COLLISION_CHECK_PASS` **未取得**；装配语义、真实工具和连续路径安全未验收。
- `DEFERRED_DATA_UNAVAILABLE`：原 41 组数据、历史展开 URDF 原文件；未冒称历史重放。
- `PHYSICAL_MOTION_NOT_RUN`：实机完全未参与；物理关节/相机/源目标帧/TCP、网口、时间语义及接触力学均未验收。

下一步优先恢复原始数据与展开模型精确身份、实测 TCP/插头/网口关系、审核装配碰撞与工具几何，再独立实现阶段条件化任务约束及同输入消融。当前有模型软件证据和可观察回放，没有实机或接触成功证据；不自动启动后续实机或云端任务。
