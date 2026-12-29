# V12 · 工位与环境相机

2026-12-29 车端实时 CameraInfo。原始 RGB，fx/fy/cx/cy 以像素计。

|话题|尺寸|内参|畸变|
|---|---|---|---|
|/environment/rgb/camera_info|640×360|360.0033, 360.0033, 323.7459, 179.7325|rational_polynomial，−0.01779047, 0.00302852, 0.00023165, 0.00005195, 0,0,0,0|
|/d405/wrist/color/camera_info|848×480|433.5418, 432.5658, 416.4066, 240.7594|plumb_bob，−0.05307247, 0.05723447, −0.00017905, 0.00023548, −0.01868131|

腕部复用[初版手眼](HANDEYE_INITIAL_RESULT_20261202.md)，T_base_wrist=T_base_link4 T_link4_camera。手眼使用已校正 RGB，应用时匹配相应 P，不能二次去畸变。腕部初始可无目标。

历史板为 9×6 内角，24 mm 边长。现场确认仍为原板，水平固定在环境相机完整视野内，避开臂和线缆，标出首角 O，沿长边第 9 角 B 和短边第 6 角 C。量三点在 base_link 的 XYZ，内角跨度应为 192 和 120 mm。基座原点和桌面不可混用。拍无裁切原图，避开眩光。记录至少一个独立检验点，另取不同深度和方向检验。处理前核对检测顺序和实体标记，排除平面翻转。

在安装 OpenCV 的项目 Python 环境中运行 `python -m deployment.local.e6.environment_pose raw.png measured.yaml`。文件结构如下，空项需填实测值。两项 reverse 分别翻转角点行、列。

```yaml
height_width: [360,640]
K: [360.0033,0,323.7459,0,360.0033,179.7325,0,0,1]
D: [-0.01779047,0.00302852,0.00023165,0.00005195,0,0,0,0]
corners_base_mm: []  # O、B、C 三行 XYZ
independent_xyzuv: []  # 每行 X Y Z mm 和 u v px，禁止重用拟合点
reverse_rows: false
reverse_cols: false
```

正交化构造 T_base_board。IPPE 求 T_camera_board，保留正深度候选。T_base_camera=T_base_board inv(T_camera_board)。检查训练重投影 RMS、独立像素误差、不同位置解的一致性及已知平面上反投影毫米误差。程序输出前两项，独立毫米验证需现场几何。通过核验后将选中的 4×4 米制矩阵存入个人 YAML 的 calibration.base_from_environment_optical，原图和测量表私存。

另量末端系到两指中心的 tcp_offset_m、指中心至插头尖端的 connector_offset_m、基座系网口中心 port_center_m 和面板朝外单位法向 panel_normal。工位以网口中心为原点，X 为负法向即插入方向，Z 为面板向上投影到垂直 X 的平面并归一，Y=Z×X。当前均未实测，保留 null，不用设计尺寸冒充实测坐标。
