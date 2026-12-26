# 1.8-E1 · 冻结 LIBERO 的 State 计算路径

2026-12-26 · 静态核查与历史实验交叉验证。复用 [B](14_Phase18B_Real_Dual_GPU.md)、[C](15_Phase18C_Policy_Response.md)、[R1.5](03_Pi05_LIBERO_Official_Contract_R15.md)。Mac 本地 OpenPI-RLT HEAD 与 B 记录一致，工作树干净。本轮未登录历史 GPU 节点，不能核验当前进程。

[固定源码树](https://github.com/Yyshadow/openpi-RLT/tree/c1e40ac360185778c98cf20da2820e22d2d415e7) · [上游发布列表](https://github.com/Physical-Intelligence/openpi#model-checkpoints) · [训练配置](https://github.com/Yyshadow/openpi-RLT/blob/c1e40ac360185778c98cf20da2820e22d2d415e7/src/openpi/training/config.py#L826)

## 源码确认（路径相对 src/openpi）

1. training/config.py 的 pi05_libero 使用 Pi0Config(pi05=True, action_horizon=10, discrete_state_input=False)，physical-intelligence/libero，prompt_from_task=True，extra_delta_transform=False。examples/libero/convert_libero_data_to_lerobot.py 复制数据集 state，不定义坐标。examples/libero/main.py:133 的评测约定依次是 robot0_eef_pos 三维、robot0_eef_quat 转轴角向量三维、robot0_gripper_qpos 两维。按仿真惯例理解为世界系米、旋转向量弧度、两指滑动关节米。不能从八维形状证明训练集所有样本的原点、指序、符号或与真实基座及夹爪的对应。
2. policies/policy_config.py:create_trained_policy 装入权重和 assets/physical-intelligence/libero/norm_stats.json。policies/libero_policy.py:LiberoInputs 直接索引 observation/state（缺字段报错），映射两图和 mask。transforms.Normalize 按通道 q01/q99，一次计算 2(x−q01)/(q99−q01+1e−6)−1。ModelTransformFactory 调整图像，TokenizePrompt:256 在此配置向 tokenizer 传 None，PadStatesAndActions 将 8 维补至 32。该内部填充不能用来伪造物理状态。
3. policies/policy.py:Policy.infer 经 Observation.from_dict 进入 models/pi0.py。embed_prefix 使用图像和文本；embed_suffix:163 仅普通 pi0 对 obs.state 做 state_proj，pi05 动作专家使用带时间条件的噪声动作。compute_loss 与 sample_actions 共用 embedding。采样读取 state.shape[0] 组织 batch，数值不进入该预测链。模型外仍有结构、归一化和回传用途。
4. 输出经 Unnormalize、LiberoOutputs 取前七通道，未启用 AbsoluteActions 回加。固定噪声下修改合法 State 不应影响原始或解码动作。之后本地 FK/IK 起点变化仍可改变轨迹。没有发现调用端漏接有效路径。

## 证据边界

C 的三种子 S0–4 在不同归一化数值下七维输出差为零，未保存全部网络内部张量。B 记录加载 16 个文件及官方统计，配置与发布用途一致。按该训练配方会读真实样本 State，但策略损失没有数值条件化路径。发布权重实际训练作业配置、预训练混合及历史中间版本没有不可变训练日志证明，不能外推为从未使用状态。修改开关会改变提示分布，不能据此推定学会物理对应。
