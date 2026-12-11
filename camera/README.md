# JetRover camera and hand-eye calibration

The existing `ros2/d405_bringup` package wraps the installed RealSense ROS 4.55.1 / librealsense 2.55.1 driver. It starts only the D405. It does not start robot bringup or open the RRC serial port. On the audited JetRover the color and depth topics are 848×480, configured at 30 FPS; the color image is `rgb8` in `wrist_color_optical_frame`, depth is `16UC1` in `wrist_depth_optical_frame`. The depth scale is not independently verified. Color `image_rect_raw` has nonzero `CameraInfo.d`; the collector deliberately uses projection matrix `P` with zero distortion for this rectified stream.

`ros2/handeye_calibration` is a read-only ROS2 sample collector. `calibration/solve.py` is the ROS-free offline solver. [Detailed procedure and frame contract](calibration/README.md).

## Live audit — 2026-12-11

The unchanged D405 manual launch was exercised with RGB/depth/CameraInfo. SDK serial 262622274500 matches history although the USB descriptor uses 262723079832. The DaBai DCW uses vendor orbbec_camera 1.5.11 at /home/ubuntu/third_party/orbbec_ws/install, through peripherals/launch/include/dabai_dcw.launch.py; it is not the older ascamera_listener driver. See [the dated audit](../docs/real_operation/DUAL_CAMERA_20261211.md).

Cameras are on demand, without new boot services or automatic restarts. Check actual owners before launching duplicates. Ctrl-C in the foreground launch terminal stops only that camera; for existing managed processes identify their exact group/unit. Never restart whole-robot bringup to recover a camera: it can run init_pose. Final dual-camera commands and acceptance will be added after testing.


## Build the independent project overlay

Run on JetRover from `/home/ubuntu/zsy_projects/Cable_robot`:

```bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
colcon --log-base /home/ubuntu/zsy_projects/runtime/ros2_overlay/log build \
  --base-paths "$PWD/cable_robot_control" "$PWD/cable_robot_vla" "$PWD/camera/ros2/d405_bringup" "$PWD/camera/ros2/handeye_calibration" \
  --build-base /home/ubuntu/zsy_projects/runtime/ros2_overlay/build \
  --install-base /home/ubuntu/zsy_projects/runtime/ros2_overlay/install --symlink-install
source /home/ubuntu/zsy_projects/runtime/ros2_overlay/install/setup.bash
ros2 pkg prefix handeye_calibration
ros2 pkg executables handeye_calibration
```

For the collector's nominal FK, expose the separately installed exact `urdf-parser-py==0.0.4` and the repository's `workspace_analysis` package:

```bash
export PYTHONPATH="/home/ubuntu/zsy_projects/runtime/python:$PWD/workspace_analysis/src:$PYTHONPATH"
```

Check that no D405 node is already running before starting another one:

```bash
ros2 node list
ros2 launch d405_bringup d405.launch.py
```

Camera launch should run in its own terminal. It does not grant arm motion or feedback ownership. See the [procedure](calibration/README.md) before attempting capture.
