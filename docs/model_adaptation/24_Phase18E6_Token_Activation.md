# E6-B/D · 源码与接口审查（2026-12-27）

[固定 RLT](https://github.com/Yyshadow/openpi-RLT/tree/c1e40ac360185778c98cf20da2820e22d2d415e7/src/openpi) 与 [上游配置](https://github.com/Physical-Intelligence/openpi/blob/main/src/openpi/training/config.py) 对应项一致。[上游问题 687](https://github.com/Physical-Intelligence/openpi/issues/687) 提出同一疑问。未找到能确认关闭原因的作者说明。[π0.5 论文](https://arxiv.org/abs/2504.16054) 不能证明发布权重的完整训练过程。

1. models/pi0_config.py:38 默认 pi05 使用 200 长度且打开离散输入。training/config.py:826 显式关闭，未说明原因。两组均无 extra_delta_transform。只在创建 data 和网络前 replace 配置，保留原版。
2. policies/libero_policy.py 从 observation/state 取 3 米制坐标、3 弧度旋转向量和 2 指关节位置（评测约定）。policies/policy_config.py 的 JAX 路径先按原统计 Normalize 一次，2(x−q01)/(q99−q01+1e−6)−1。transforms.py:256 决定是否把八维值交给 tokenizer，之后才补到 32。
3. models/tokenizer.py:22 清理下划线和换行。False 用 BOS 加任务，换行另编码。True 用 BOS 加 Task、State 八个十进制整数、分号换行和 Action 提示。分箱边界 −1+k/128，k=0…255。低于 −1 得 −1，高端饱和 255。整数与词元数不一一对应。超长保留前 200，短输入补零并屏蔽。models/pi0.py:140 将有效位并入可见前缀，动作后缀可关注它。π0.5 无连续 state_proj。未发现开关新增网络参数。
4. [实验入口](../../deployment/local/e6/run.py) 沿用官方 Policy.infer 和变换顺序，JAX restore 后禁用默认额外参数过滤。保留原始 [10,32]、反归一化后 [10,7] 和显式噪声摘要。真实加载、分词、动作响应均待实例验证。CPU 测试直接执行固定 tokenize 方法，用字符记录器检验文本、分箱和截断，不报告替代词元。
5. [映射](../../deployment/local/e6/inputs.py) 读取已用 E3 复核的 base_link → end_effector_link 名义 FK。A 原样，B 同向基座平移到统计中心、无工具偏移，C 首工位各轴 ±0.10 m 假设范围映到 q01–99，仅改位置，D 固定首工位对齐统计中心位姿，默认单位尺度。以上均为诊断，指位默认零。右乘工具、左乘基座，位置可沿源轴分别缩放。E 逆变换对空间系旋转用共轭，补偿工具杆臂。保留 source_faithful 和独立夹爪。未用于真机。
6. D1 仅取第 1/5/9 时刻，接收跨度 40.16/42.08/48.87 ms。两次起点相同，循环打乱可能无效。历史 B/C 本地报告未确认有配套原图。服务器先核查历史 H18_EbhM2R 与 D1 私有目录，不拿摘要代图。
