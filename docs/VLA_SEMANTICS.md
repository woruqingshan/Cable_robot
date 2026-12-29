# V14.2 | JetRover 语义与几何实验

2026-12-29，开发基线 856f7cc。只完成软件和历史几何复算。车端与 AutoDL 代码、实际加载进程、相机、真实推理和运动均待验证。本轮没有修改驱动、开机配置、夹爪或硬件控制。使用 [现有启动、停止及端云转发流程](VLA_EXPERIMENT_GUIDE.md)。两端先核对工作区，干净时在原运行副本快进更新，核对 git rev-parse HEAD 和实际启动脚本路径。仍在运行的旧服务不会自动更新。

## 1. 固定 B，先看空间

车端就绪时运行以下只读命令。预测前先确认实际读到的 YAML。旧个人配置缺少 candidate_policy、geometry_policy 时，备份个人文件，对照项目模板补齐，保留已核实的现场数据。B 指令五轴为 [500,652,238,235,500]，另存当次实测值。preview 不会调姿。

```bash
~/jet status
~/jet vla status
~/jet vla config
~/jet vla preview --cycles 1 --execution-horizon 3
~/jet vla preview --cycles 1 --execution-horizon 3 --full-cube
```

- 两次预览会重新拍照。直接比较同一个 workspace.json 内的 requested_mm、site_mm、effective_mm、trimmed_mm 和 travel_from_start_mm，各行按 X/Y/Z 排列，最后一项两列为负向和正向余量。只表示末端矩形范围，不表示整臂可达。
- --full-cube 仅允许 preview，忽略现场框，保持以本次初始 FK 为中心的 YAML 半边长，默认 300 mm。真实 run 仍需 site_mm、chassis_margin_mm。预览不代替实际反馈和在线检查。
- 在 B 附近 X=142.124 mm，若沿用 X 上界 145，向前仅余 2.876 mm。V13 第二轮候选持续向 −X，该方向并未触及现场框。把现场固定障碍物、线缆、全臂与末端工具的运动范围换算到 base_link。只扩大核实过的侧面，使用 `--site-mm XMIN XMAX YMIN YMAX ZMIN ZMAX` 输入六个绝对毫米数，依次用于 config、preview 和现场确认的 run。每次独立生效，不写个人文件。持久设置编辑个人 YAML 的 workspace.site_mm。不要照搬历史数值。
- 真实运动须有已确认的起点、运动范围与现场监督。默认 H3，平移 100 mm、旋转 5°、2 s 起、22 Pulse/s、每组观测 15 s、起点差 3 Pulse、设备与 URDF 限位及原有反馈异常保护。反馈异常、实际越界和人工 STOP 不自动恢复。几何停发锁定至本批结束，observe_only 允许后续只读推理。硬件停止效果须现场确认。双指未标定，保持 hold。

## 2. 采集八个场景

保持相机、机械臂、照明和背景不变。固定同一参考、E/E、同一 B 姿态。用夹具标出中心、左右及上下点位，记录中心间距和基座轴定义，左右以基座 +Y/−Y 为准。对称点放置时尽量等深、等高。同型号黄、蓝插头交换位置，保持朝向和线材形状相近。手离开画面再采。确认环境相机可见目标，另记腕部可见性。画面中只有黄色网线时先做单目标组。

在 JetRover 上，双相机、云端常驻推理和隧道就绪后执行。脚本逐场提示，一次取一帧双图和实测状态，只使用 preview。需要固定参考和 exploration 模式。

```bash
cd "$(dirname "$(readlink -f ~/jet)")/../.."
git status -sb
git rev-parse HEAD
bash deployment/local/capture_semantics.sh "$HOME/sem01"
```

默认依次为 yl_br、bl_yr、center、absent、left、right、up、down。也可以在目录参数后追加要采集的场景名。单次中断后只补剩余名称，不覆盖已有目录。缺蓝色时选 center absent left right up down。正式复验用新目录 sem02、sem03 随机打乱顺序，独立重新摆放。不要把同一帧的十个种子当作十个独立场景。

每个目录只保存评估必需的私有文件。通过原有 SSH 方式将整组目录从小车复制到 AutoDL 的个人目录，必要时经 Mac 中转。不要提交原始图片和状态。云端分配独立评估时段，结束现场实验后检查显存，避免与在线服务争用。若服务不再需要可用 ~/vla stop。

## 3. 配对评估

AutoDL 端使用绝对路径。可先拿 V13 私有运行目录替代 sem01 做单场景通路验证。目录内须有 obs00/wire.json、fk.json、reply.json 及上级 effective_config.yaml、reference.json。指定新输出名。

```bash
~/vla evaluate "$HOME/sem01" "$HOME/sem01-pilot.jsonl" --suite semantics --seed-count 3
~/vla evaluate "$HOME/sem01" "$HOME/sem01-full.jsonl" --suite semantics --seed-count 10
```

8 场景 × 15 条件 × 2 种 State 输入方式 × 3 或 10 个配对种子，共 720 或 2400 次。正式组包含试跑种子，禁止合并当独立样本。15 条件包括六个方向、开闭、静止、趋近黄或蓝、黄色同义改写、黄蓝各一个抓取提示、黄色原句重复。保留完整 10×7、Token、Mask、噪声摘要、图像身份、实测和固定状态。每组固定 SCENES 顺序中首个有效场景的实测状态，按场景切换双图，同一配对使用相同噪声。True/False 也改变文本格式，不是纯粹的数值消融。

### 判读顺序

1. 先核对 summary.json 后缀文件中的 scenes、anchor_scene 和重复对照 repeat_l2。检查 color_token_changes 与 paired_trials 是否相等。若不同文本没有改变有效 Token，先查处理链路。种子波动见 seed_std_mm，逐组原始结果见 JSONL。重复对照只衡量重推理噪声。
2. single_target 显示目标在 +Y 与 −Y、+Z 与 −Z 时黄插头动作的配对差。mean_first_mm 对比空场和有目标的方向偏置。对称位置使用相同种子。只有视觉变化时不能推断目标识别。
3. 核心指标 swap。定义 A 为黄 +Y 蓝 −Y，B 为两者对调。计算同图下黄指令减蓝指令的累计 Y 分量 D。预期 D_A>0 且 D_B<0。both_correct 统计同时满足的种子，contrast_mm 为 (D_A−D_B)/2。以 H3 为主要结果，辅看 H1/H5/H10。正负号正确仍需超过重复噪声并跨独立摆放复现。该指标只说明相对偏向，不能证明成功抓取。基座映射未校准时同时检查原生动作和实际坐标定义。
4. 每个 groups/pairs 记录相反指令、颜色、同义句、重复及静止对照。native_l2 仅表征原生动作序列差异。轴向 signed_hit 假设前、左、上对应基座 +X、+Y、+Z。开闭指标使用源模型符号，不驱动夹爪。若源环境正常、真实场景无稳定颜色响应，再准备真实示范微调。若两者都失败先复查源任务、观测及推理链。LIBERO 原生任务成功率需独立使用源环境验证，此套件不包含仿真。
5. 对同一预测保存源 OSC 平移、现有 E 映射、保方向等步长对照。令 u 为裁剪解码后的平移，R 为基座到源系旋转，S 为 E 比例。现有 e=Rᵀ(u/S)，对照为 Rᵀu·‖e‖/‖u‖，零向量保持零。仅适用于当前零工具杠杆的 E。这个对照保持每步模长，牺牲了 E 的逐轴逆映射一致性。动作序列求和是名义趋势，不能替代反馈 FK 或实测轨迹。分析输出禁止执行。
6. 现场独立完成非接触 H3 观察。按已确认的现场范围使用 `~/jet vla run --cycles 30 --execution-horizon 3`，观察 full_chunk、partial_chunk、inference_only、sent 和 geometry_stop。对比 H1/H5 时重置到同一起点，按相同实际子步数另报结果。stepNN/plan.json 的 remaining_age_s 可解释 H5 中断。避开人与目标接触。语义数据采集不依赖该运动实验。

## 软件证据与边界

- 用项目 JetRover Xacro、STL 和 V13 两段 Pulse 路径，以独立 FK 代替 PyKDL 进行离线复算。第二段 link2 旧下界 3.242 mm，在 5 mm 阈值下仅复核有歧义的三角形，路径下界 5.255 mm，独立网格表面距离约 9.464 mm。同一终点按 10 mm 复核仍拒绝。不同阈值复核的三角形数量不同，不能比较下界当实测距离。限制项会保存 link、part、pulse 及 bound_mm。已建模部件以外物体、装配误差和真实刹停距离仍未知。
- 本地测试命令为 `PYTHONPATH=workspace_analysis/src python -m unittest deployment.local.e6.test_e6 deployment.local.e6.test_v14_semantics`。使用模拟策略验证 720 条记录、方向变换、空间裁剪、配对汇总和防覆盖。未验证实际分词器、GPU、车端耗时或运动。无新增硬件依赖。回退时恢复原配置并在旧版本副本复核服务身份，不把历史观测作为运动输入。
