# E6 · CPU 复核与服务器实验入口

2026-12-27。[设计](../../23_Phase18E6_State_Conditioning.md) · [源码与映射](../../24_Phase18E6_Token_Activation.md) · [代码](../../../../deployment/local/e6) · [配置](config.yaml) · [CSV](metrics.csv) · [摘要](summary.json)。

[固定版本 README](https://github.com/Yyshadow/openpi-RLT/blob/c1e40ac360185778c98cf20da2820e22d2d415e7/examples/libero/README.md#L66-L67) 明确把发布权重归于 pi05_libero 训练配置。其公开配方关闭离散输入，缺少当时完整训练日志和关闭动机。True 是改变输入格式的冻结推理实验。

![历史归一化状态的离散分箱](figures/bins.svg)

## 结果边界

一组 C 观测，三个种子，每种子五个状态，False 的 12 个非基准对照均无词元或解码动作变化。按源码对保存的归一化值重新分箱得四种向量。S3 与 S0 的 Rx 都在下界外，差 0.2 rad 仍为 −1。S1 有三个分量越界。此处的越界指超出归一化 ±1，不能等同物理不可行。未记录 True 真实词元或推理。既有 C 组只用于审计，D1 新试验采用首组原图与 A1 指令，不能直接同 C 配对。

复核 9 条 D1 meta，3 对原图 SHA、角色、分辨率、六路反馈、名义 FK 对齐，单一场景两个不同 Pulse 起点。原 actions.jsonl 全部噪声摘要复现。S0 物理全零与分位数中点不同。实际 q01、q99 留待服务器读取并存入每行。禁止用其他模型统计替代。

## CPU 验证

仓库根目录使用已有 Phase20 环境，设置 PYTHONPATH 包含仓库、workspace_analysis/src、workspace_analysis/tests 和 cable_robot_vla。RLT 指向固定源码。Mac 采用已有 Python 3.9 兼容测试副本，未验证全新安装。分析需要 OpenCV，真实分词另需原版 SentencePiece、词表和统计。以下 D1 目录包含本地私有 actions.jsonl。

```bash
python -m unittest deployment.local.e6.test_e6 deployment.local.tests.test_phase18e deployment.local.tests.test_phase19 deployment.local.tests.test_phase20 deployment.local.v4.test_v4
python -m deployment.local.e6.audit docs/model_adaptation/results/phase18bc/response.json "$TEMP_AUDIT"
python -m deployment.local.e6.smoke "$D1" "$URDF" "$SERVO"
```

18 项通过，含刻意截断。模拟 pilot 33、mapping 27、scan 48、center 48，共 156 条。模拟后面三项仅用一个种子，检验 CSV、JSON、146 张临时 PNG 与严格前缀。模拟结果自动清理。零动作可通过 10 步，说明只看通过率存在偏差。

## AutoDL（待用户开启）

1. 检查远端身份、分支、未提交内容及 HEAD。干净且可快进才 fetch 后 merge --ff-only 对应远程分支，否则保留原目录，在独立 worktree 检出核准 SHA。核验 GPU 型号、显存、JAX 0.5.3、固定 RLT、LeRobot 和历史环境。复用 pi05_env.sh check，禁止 build、下载、启动服务或修改车端。
2. 创建仓库外仅本人可读的新 RUN，私下传入 D1 的 0.json、1.json、2.json、meta.json、design.json，核对 SHA256。按原环境检查缓存词表、16 文件共 12439085481 B、统计摘要、参数树。先分词再推理。两个开关分进程运行，避免同时驻留两份权重。每次写新文件，失败保留记录。

```bash
P=deployment/local/e6/probe.sh
bash "$P" "$RUN" pilot false tokens
bash "$P" "$RUN" pilot true tokens
# Inspect mask, token IDs, normalized values and truncation before proceeding.
bash "$P" "$RUN" pilot false infer
# Require A0 = A1 = A1r within measured repeat error.
bash "$P" "$RUN" pilot true infer
```

首批单指令 9+24 次，含每种子 A1r、B1r 各一次。B2–4 相对 B1 各加 0.1 m，B5 为旋转向量第一分量加 0.2 rad，B6 为双指 ±0.02 m。比较 B1 对 B0 的 within_true_raw、vs_zero 和同输入重复底噪，B2–6 对 B1 看 raw_l2 和 l2。B0 对 A0 的 format_l2 单列。检查分箱相同、令牌未变、异种子方向反转。保存冷启动和预热后端到端时间，显存为 JAX 进程累计峰值。历史 4080 两轮加载编译约 182 秒，预热 33 次约 4 秒，不含连接、校验和传输。实际 5090 待测。

仅在实际预测有可复现响应后考虑以下分开执行的扩展。scan、center 每指令各 144 次，mapping 每指令 81 次。先单指令再评估追加 --tasks A1 A2 等。不同批次新建私有目录。

```bash
bash "$P" "$RUN" scan true infer
bash "$P" "$RUN" center true infer
bash "$P" "$RUN" mapping false infer
bash "$P" "$RUN" mapping true infer
```

3. 生成输出 sha256sum 清单，私有传回后逐件核验 SHA、行数、种子、唯一配对与有限数值，双份保存后通知关机。分析在原 Phase20 主机运行，每阶段独立目录。

```bash
python -m deployment.local.e6.analyze "$D1" "$URDF" "$SERVO" "$OUT" "$RETURNED"/pilot_*_infer.jsonl
```

各列按本列绝对最大值缩放，表格数字为均值，点为单次。热图为通道差范数，扫描曲线横轴小写 mm、大写 deg、g 为分位区间比例。旋转用源系左乘组合。前缀误差仅统计通过步骤。目标方向无独立基座标注，NA。E6-0…8 依次为 False 零、True 零、直接、平移对齐、工作区、相对、错配、循环打乱、统计中心。映射组同起点配对，检查 shuffle_changed，再比较前缀、源位移、实际量化路径和动作幅度。没有独立工位留出，不能确定最佳方案。后续标定跨构型及真实闭环另行准入。
