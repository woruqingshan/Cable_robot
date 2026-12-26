# State 后训练决策 · 2026-12-27

沿用 [E1](../model_adaptation/18_Phase18E1_State_Contract.md) 和 [E2](../model_adaptation/19_Phase18E2_State_Routes.md) 的固定推理栈。训练、权重下载、显存测试均 NOT_RUN。

**先采集、验证标签，再训练。** 目前优先 E。若已有连续示范和稳定的分组留出，首先尝试 A，B 留作连续编码消融。动作空间是独立决策。原生 JetRover 六维关节目标不能送入 LIBERO 七维解码。训练六维任务时单独注册数据转换和解码、重算统计、绑定新模型身份；若保留 OSC 头，必须有经坐标、控制器和时间尺度验证的动作标签，不能把反馈差值直接当专家命令。

|路线|条件化、权重与改动|双图、动作与数据|成本与下游|
|---|---|---|---|
|A π₀.₅ 离散|复用已有权重，新增 TrainConfig 与数据转换，TokenizePrompt 编码量化状态；训练语言/动作专家低秩参数，核验提示截断|保留双图+语言，训练三种状态各自的数值统计；新六维输出切片需独立监督|先小 batch JAX LoRA，控制时序和噪声；可导出固定策略给后续 RL，不能直接复用 token 权重|
|B 连续编码|改 models/pi0.py，在 embed_suffix 加状态投影、mask 及位置编码，核验旧树缺参，仅初始化新增参数；先投影再专家 LoRA|沿用 A 相机和标签；多构型示范，需对照零投影|额外开发和显存待测；下游需重新定义 latent 接口|
|C π₀|pi0_base 有连续 state_proj，换同系列初始化及数据配置；pi0_libero 配方有额外 delta，不能套现有后处理|两图+语言，重设时间窗与动作转换；建议同一批示范|JAX LoRA 候选；权重和骨干改变形成混杂|
|D SmolVLA|smolvla_base 有 6 维状态与动作、可训练投影，核对相机槽、归一化和关节轴；重建 processor，训练投影/动作头|三图槽向双图适配须验证缺槽 mask；需本体示范|小模型优先测部分微调，PEFT 支持依具体版本验证；RL 接口需重做|
|E 冻结外部|原 pi05_libero 不改参数，FK/IK 使用实测状态|双图+语言、10×7，复用适配器，无训练数据要求|已有历史推理；适合独立比较规划器|

官方 OpenPI 硬件表给出 LoRA >22.5 GB、全量 >70 GB。32 GB 仅支持试探小批量的预算判断；官方 PyTorch 章节列出 LoRA 暂不支持，先核对 JAX 权重树、可训练参数过滤、优化器与峰值，勿直接承诺 5090 跑通。原生状态带来的收益和跨 checkpoint 差异分开评价。

实验顺序：5–10 条调试时序和小样本拟合，20/50/100 条嵌套子集学习曲线，固定任务、图像、动作、随机种子、数据划分和控制频率。先冻结外部基线，再同骨干 No-State / Joint / Cartesian / Hybrid；匹配、错配、按传感噪声扰动，比较冻结、LoRA、部分解冻。看独立组动作误差、方向、严格 H、错配敏感性及额外延时，最后现场审核实际任务成功。若只有错配变化没有匹配收益，暂不投入更大训练。现有 D1 无专家执行标签。

依据：[π₀.₅ 论文](https://arxiv.org/abs/2504.16054) · [OpenPI 发布权重与显存](https://github.com/Physical-Intelligence/openpi) · [训练配置](https://github.com/Physical-Intelligence/openpi/blob/main/src/openpi/training/config.py) · [SmolVLA 论文](https://arxiv.org/abs/2506.01844) · [权重配置](https://huggingface.co/lerobot/smolvla_base/blob/main/config.json)。RL Token 仅为后续接口假设，未经联合训练验证。

