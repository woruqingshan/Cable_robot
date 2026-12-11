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

## Phase 3/4 local acceptance

Status: SOFTWARE_PASS / LIVE_PASS_WITH_LIMITATIONS. No physical motion, spatial
calibration, pointcloud fusion, driver modification, model training or GPU startup.
The user confirmed AutoDL is off; genuine dual-image cloud inference and cloud
FastAPI/HTTP regression are NOT_RUN. An initial bounded reachability probe to the
documented endpoint was remotely closed; no instance was started.

### Implementation and runtime boundaries

- New environment_camera_bringup includes the actual vendor standalone DaBai
  launch. orbbec_camera 1.5.11 (source checkout 5e46ced56e6861cfd31fe64cba22982c03255867),
  SDK serial CH28A5300E4, firmware RD2460. Only the wrapper is project code.
- D405's existing launch and handeye results are unchanged. Both camera wrappers
  are in runtime/ros2_overlay. Final incremental build covered cable_robot_vla and
  environment_camera_bringup (two packages); only setuptools deprecation warnings.
- CameraRecordAdapter is reused with isolated camera IDs/paths, CameraInfo,
  device provenance and statistics. Legacy paths remain compatible. 16UC1 depth
  remains PNG; 32FC1 is explicitly preserved as float NPY.
- vla_protocol.camera_pairing supplies bounded history and shared nearest-neighbor
  selection to the existing strict source collector and Stage 1 research client.
  The research client adds optional environment topics, timing evidence and
  isolated recording. It keeps the legacy single-wrist entry.
- Explicit host_receive_diagnostic mode retains source headers, monotonic receipt
  times, skew, age and provenance. It does not assert physical synchronization.
  ResearchObservation validates its evidence; the cloud Camera Adapter additionally
  requires allow_host_receive_diagnostic=true. Default strict behavior remains.
- The local preview follows the handeye collector's ThreadingHTTPServer/JPEG
  pattern. FastAPI is not a JetRover preview dependency. The earlier FastAPI
  collection error arose from selecting cloud-only tests on JetRover; no package
  was installed to work around it.
- Original RRC driver source and R2/R3 solvers were not modified. The current
  authorized feedback arrangement uses the existing hash-verified read-only
  candidate, transient idc-dualcam-readonly-20261211.service, Restart=no.
  Original start_app_node.service remains stopped; no automatic full-bringup
  rollback was performed.

### Continuous 360-second run

Raw directory:
`/home/ubuntu/zsy_projects/data/experiments/dual_camera_20261211/joint_360s/run_20261211T065010Z_e523274297bf41d1b4412ad5b6d2e9d6/`

The run loaded uncommitted implementation on documented base c96872c89bcb33735c3eaf3219dc5e2c077e5a6d.
Its manifest freezes the actual Python source hashes. Later changes concern preview
presentation/snapshot consistency, removal of an unused buffer and clearer startup
rejection labels; final lifecycle and single-camera runs freeze their own hashes.
Do not describe the final Git commit as the SHA loaded by this earlier process.

| Metric | Result |
|---|---|
| Runtime | 360.14 s |
| All scheduled candidates | 708 = 537 valid Observations + 171 rejected |
| True dual-image observations | 526 |
| Single-wrist degraded observations | 11; all camera_skew_exceeded |
| Pairing success denominator | 526/537 eligible observations = 97.95%; 526/708 all candidates = 74.29% |
| Dual receipt skew Mean/P50/P95/Max | 12.68 / 10.86 / 33.52 / 49.51 ms |
| Wrist/feedback receipt skew Mean/P50/P95/Max | 8.20 / 8.09 / 16.56 / 19.96 ms |
| Rejections | 169 IMAGE_STATE_RECEIVE_SKEW_EXCEEDED; 2 startup missing-input candidates |
| Wrist RGB / depth receive Hz | 23.16 / 19.16 |
| Environment RGB / depth receive Hz | 23.80 / 28.00 |
| Raw feedback messages | 3579/3579 complete |
| Feedback status receive Hz | 8.98 |
| Driver invalid counter | 1 before and 1 after; no new invalid cycle during this window |
| Encoded request size Mean / Max | 1,412,141 / 1,672,674 bytes; existing limits retained |
| Repeated / backwards image stamps | 0 in both RGB/depth stream diagnostics and bounded RGB buffers |
| Source gap Max, wrist RGB / environment RGB | 400.12 / 272.11 ms |
| Resources (separate 300-s overlapping camera window) | CPU mean 49.85%, P95 56.65%, max 89.37%; available memory minimum 10.70 GiB |

Receive Hz is a subscriber/recording measurement, not proof of physical camera
exposure rate or an exact dropped-frame count. Large-gap counters were nonzero.
The initial 20-second rates and later recording rates have different startup,
recording, GUI and test loads, so they are not a controlled performance comparison.
An initial duplicate wrist PNG encode was removed from the dual path and sampled
sensor recording was set to 0.2 Hz; thresholds stayed 50 ms / 20 ms / 0.5 s.
All raw candidates, reasons and hashes remain outside Git. No historical environment
image was substituted.

### Timestamp, depth and camera interface findings

Current Orbbec parameters: time_domain=device, enable_sync_host_time=true,
depth_registration=true, align_mode=HW, enable_depth_scale=true. D405 reports
global_time_enabled=true and Sync Mode Off. These settings do not prove synchronized
exposures or device-level sampling times. Source headers are retained separately;
this task's acceptance uses explicitly marked host receipt diagnostics.

Environment RGB/depth 640x360 rgb8/16UC1 with environment_color_optical_frame and
matching CameraInfo; D405 848x480 rgb8/16UC1, wrist_color_optical_frame /
wrist_depth_optical_frame. Topics and exact source/build/start/stop/recovery commands
are in [camera/README](../../camera/README.md). Vendor Orbbec source multiplies
depth by getValueScale(), documented in its SDK as millimeters. Geometric depth
accuracy and D405 depth scale are not independently verified.

### Lifecycle, degradation and software validation

The final lifecycle run checks both cameras independently: stopping environment
leaves wrist fresh and yields environment_stale degradation; restarting it restores
pairing. Stopping D405 leaves environment fresh and prevents complete Observation
construction; restarting D405 restores both. Details and counts are in the committed
[aggregate summary](experiments/dual_camera_20261211/summary.json). Driver stop was
tested using SIGINT to the verified launch process group, with group exit checked
before relaunching. No permanent service configuration was changed.

A first restart attempt failed because an older shell had not re-sourced the
overlay after the new package build. ros2 pkg prefix diagnosed it; reloading
runtime/ros2_overlay/install/setup.bash fixed it. That failed run remains in raw
evidence and is excluded from final lifecycle acceptance. A clean shell test then
confirmed the documented source order, package prefixes and cv_bridge/rclpy imports.

Final software selection: 122 passed (63 local integration/legacy/ROS-node quality
checks plus 59 protocol checks). It covers BGR/RGB, independent camera files and
intrinsics, float depth, replay/reversed/stale images, bounded nearest pairing,
strict-source compatibility, explicit diagnostic gating/provenance, preview HTTP
query handling and stale-image 503. Cloud FastAPI/HTTP and real GPU paths were not
executed. Formal /v1/infer gate code is unchanged; R2/R3 algorithms are unchanged.

### Reuse, limits and restoration

Use the [camera runbook](../../camera/README.md) for separate launches, source order,
local-only preview and Mac SSH forwarding. The runtime identity JSON and full
captures stay under data/experiments/dual_camera_20261211; do not copy camera images
into Git. The preview/tunnel are on demand and do not survive reboot. Factory boot
behavior remains unchanged and may start DaBai/full bringup; inspect before launching
duplicates. Physical chassis connector number, hardware synchronization, independent
depth accuracy, cloud real-dual inference and physical task execution remain unverified.
