# 1.8-E2 · 跨本体 State 路线选择

2026-12-26 · 依据 [E1](18_Phase18E1_State_Contract.md)、[OpenPI 发布清单](https://github.com/Physical-Intelligence/openpi)、[固定训练配置](https://github.com/Yyshadow/openpi-RLT/blob/c1e40ac360185778c98cf20da2820e22d2d415e7/src/openpi/training/config.py)、[SmolVLA 配置](https://huggingface.co/lerobot/smolvla_base/blob/main/config.json) 和 [模型卡](https://huggingface.co/lerobot/smolvla_base)。显存判断除当前基线均为估计。未启动实例、训练或下载权重。

|路线|预测中的状态|图像与语言、动作|训练、迁移成本及 5090 32GB|研究用途|
|---|---|---|---|---|
|A pi05_libero|无，8 维仅接口|双图+语言，10×7 OSC 参考|冻结、无需示范，历史已跑|保留原始模型|
|B pi0_libero 配方|连续投影，同源八维|双图+语言，默认 50 步取七维，额外 delta 回加|仅确认训练配置，未确认对应公开成品。pi0_base 不能直接当 LIBERO 权重；训练需另评资源|分离后处理和连续投影|
|C pi05_droid|Pi0Config 默认 pi05 开离散 token，DroidInputs 七关节加夹爪|外部与腕图、语言，15×8，关节域，DroidOutputs 截八维|有冻结权重，推理预计可行，需独立部署；无已验证五转七关节映射，不兼容 OSC|验证 token 机制，不能直接控制|
|D lerobot/smolvla_base|6 维 state，train_state_proj=true|三相机槽、语言，50×6，双图缺槽处理待测|小模型推理预计可行；轴定义与归一化须逐数据集核查，建议目标示范适配|同维不等价，独立对照|
|E 轻量编码器|需训练连接至可学习接口|沿用双图语言与 10×7 需锁定输出头|需配对监督、显存实测，冻结骨干也有训练成本|同骨干条件化消融|
|F JetRover 后训练|显式本体状态|自定义双图语言，动作标签统一后再复用|需要同步示范、独立测试集，32GB 优先评估 LoRA，未证明可跑|检验域迁移|
|G A 加外部反馈|仅作用于规划与监督|双图语言及原解码不变|无需训练或新增显存，现有接口|主线和控制变量|

近期采用 G，A 作模型对照。C 可先用原生 DROID 样本验证敏感性，不跨模型归因。尚无证据支持免训练、物理对齐且兼容当前解码器的内生条件化。先完成时间配对、外参与双指映射，再考虑 E/F。固定同一 checkpoint、噪声和外部规划起点的匹配与错配对照才可隔离模型作用。
