# Dual-camera integration — 2026-12-11

## Phase 1 live audit

Repository identity: GitHub woruqingshan/Cable_robot, feat/real-operation-pipeline. JetRover clean e3b919a safely fast-forwarded to 9c3142354730b88d531ae763dca880e6d5f73944. Origin uses the existing GitHub SSH remote; fetch succeeded without changing proxy configuration. Mac historical checkouts are not development or synchronization sources.

Ubuntu 22.04.4 / aarch64 / Python 3.10.12 / ROS Humble; 15 GiB RAM, about 6.6 GiB available and 44 GiB root disk free at initial audit. NumPy 1.26.4, SciPy 1.14.1, Pydantic 2.11.1, pytest 8.3.2. PyKDL/cv_bridge/rclpy/xacro available; urdf_parser_py requires runtime/python on PYTHONPATH. rg is absent: use pathlib or installed tools rather than installing unrelated dependencies. Interactive zsh reports a corrupt history file; audit used bash without editing that history.

Initial runtime: start_app_node.service active (Restart=always), original vendor ros_robot_controller uniquely owns /dev/rrc -> ttyACM0; original node SHA256 4d37d84c6eff0629f5f73ddca2b140cc0af555175fe3f68f8a3359123a716627. No /idc_vla/real raw/status/pulse_state publishers in a 20-second capture. /controller_manager/servo_states remains commanded cache. Existing Orbbec camera container is a child of full bringup. No project D405 process initially.

Hardware:
- D405 VID:PID 8086:0b5b, USB path 2-3, 5000 Mb/s. USB descriptor serial 262723079832 differs from SDK serial 262622274500; SDK serial matches historical documentation. Do not infer camera replacement from this descriptor difference. Firmware 5.15.1.55; synchronization off.
- DaBai DCW RGB 2bc5:0559, USB path 1-2.4.2.3, serial CH28A5300E4; depth 2bc5:0659 at 1-2.4.2.1. Both 480 Mb/s. RRC 1a86:55d4 at 1-2.1 shares USB2 ancestry; D405 is on USB3. OS topology does not independently establish the chassis connector's printed number.
- Official Orin wiring reference labels connector 9 a reserved expansion port: https://wiki.hiwonder.com/projects/JetRover/en/jetson-orin-nano/docs/1.Quick_Start_Guide.html . Physical mapping still needs operator confirmation.

Actual environment driver: orbbec_camera 1.5.11 at /home/ubuntu/third_party/orbbec_ws/install/orbbec_camera. Source /home/ubuntu/third_party/orbbec_ws/src/OrbbecSDK_ROS2. Vendor peripherals/launch/depth_camera.launch.py chooses launch/include/dabai_dcw.launch.py for DEPTH_CAMERA_TYPE=Dabai. This independently creates an Orbbec component container; it does not require robot bringup or RRC. The older ascamera_listener installation also exists but is not this live camera's driver.

D405 lifecycle: installed realsense2_camera wrapper via unchanged camera/ros2/d405_bringup/launch/d405.launch.py; project ros2_overlay; manual ros2 launch d405_bringup d405.launch.py. Color/depth configured 848x480x30, no alignment/pointcloud. CameraRecordAdapter handles CvBridge conversion, sampled PNG/hash and stream diagnostics; handeye collector has loopback JPEG preview, passive feedback subscriptions and offline solver. No calibration changed.

Initial 20-second simultaneous capture (includes D405 startup): wrist RGB 26.79 Hz, depth 21.83 Hz; environment RGB 25.86 Hz, depth 24.17 Hz. All four sampled streams had zero duplicate/backward stamps. Wrist frames wrist_color_optical_frame / wrist_depth_optical_frame; environment both depth_cam_color_optical_frame because vendor depth registration is enabled. RGB rgb8 and depth 16UC1. Both cameras supplied matching-size RGB/depth CameraInfo. These rates are an initial short capture, not final five-minute acceptance.

Source headers and host receive times are different evidence. Installed Orbbec configuration and source timestamp paths must be checked against actual parameters; sharing one Jetson does not establish exposure synchronization. Keep camera_time_semantics_verified=false until justified. Host-receive pairing is diagnostic only.

## Authorized transition

The user explicitly authorized temporarily stopping the original whole-car service, verifying RRC release, and running the existing hash-verified read-only feedback candidate at 10 Hz. This does not authorize full bringup restart or permanent service changes. Candidate node/SDK/module hashes match VENDOR_FEEDBACK_INTEGRATION. Startup and final state will be recorded after verification.

## Minimum implementation scope

Reuse the vendor standalone camera launch through a small project wrapper, parameterize existing recording for isolated camera identities, share bounded nearest-neighbor pairing, extend the existing research client for optional real environment images, and use the existing loopback HTTP/JPEG preview pattern. Keep strict timestamp verification separate from explicitly marked host-receive diagnostics. No driver/control/R2/R3/model-weight changes.
