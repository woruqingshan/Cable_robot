# Camera operation — on demand

The unchanged D405 wrapper and the environment wrapper start only camera drivers.
No robot bringup, RRC access, boot service or automatic restart is added.
Historical handeye results remain unchanged. See [calibration](calibration/README.md)
and [2026-12-11 audit/acceptance](../docs/real_operation/DUAL_CAMERA_20261211.md).

## Login, environments and identity

Run on JetRover; use separate terminals for the two foreground camera launches:

```bash
ssh ubuntu@100.70.140.51
cd /home/ubuntu/zsy_projects/Cable_robot
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
source /home/ubuntu/third_party/orbbec_ws/install/setup.bash
source /home/ubuntu/zsy_projects/runtime/ros2_overlay/install/setup.bash
export PYTHONPATH="$PWD:$PWD/vla_protocol/src:$PWD/cable_robot_vla:$PWD/workspace_analysis/src:/home/ubuntu/zsy_projects/runtime/python:$PYTHONPATH"
ros2 pkg prefix d405_bringup
ros2 pkg prefix environment_camera_bringup
ros2 pkg prefix orbbec_camera
lsusb
lsusb -t
ls -l /dev/v4l/by-id/
ros2 node list
ros2 topic list
```

Expected prefixes: project runtime/ros2_overlay for the two wrappers, and
/home/ubuntu/third_party/orbbec_ws/install/orbbec_camera for the environment driver.
Do not select a camera by a guessed /dev/videoN. This boot's D405 is USB3 path 2-3;
SDK serial 262622274500 differs from USB descriptor serial 262723079832.
DaBai DCW RGB/depth use USB2 paths 1-2.4.2.3 / 1-2.4.2.1, SDK serial CH28A5300E4.
The official wiring guide calls connector 9 reserved expansion; OS topology alone
does not prove the printed connector number.

## Build only the project wrappers

The project Python and environment packages were incrementally built with the existing tools and SDK:

```bash
colcon --log-base /home/ubuntu/zsy_projects/runtime/ros2_overlay/log build \
  --base-paths "$PWD/cable_robot_vla" "$PWD/camera/ros2/environment_camera_bringup" \
  --packages-select cable_robot_vla environment_camera_bringup \
  --build-base /home/ubuntu/zsy_projects/runtime/ros2_overlay/build \
  --install-base /home/ubuntu/zsy_projects/runtime/ros2_overlay/install --symlink-install
source /home/ubuntu/zsy_projects/runtime/ros2_overlay/install/setup.bash
ros2 pkg prefix environment_camera_bringup
```

After a new package build, re-source the overlay in every existing shell before launching it.

The existing D405/handeye packages remain in that overlay. Their original build
uses base paths cable_robot_control, cable_robot_vla, camera/ros2/d405_bringup and
camera/ros2/handeye_calibration with the same build/install/log roots. Do not rebuild
the vendor workspaces for this task. The Python inspection command below explicitly
loads repository source through PYTHONPATH; Git synchronization alone does not
update arbitrary compiled installations or running processes.

## Start and stop independently

First check for existing realsense/component-container processes and Topic publishers.
The factory whole-robot service may already own DaBai after reboot.
Do not start a second driver for the same device.

Wrist terminal:

```bash
ros2 launch d405_bringup d405.launch.py
```

Environment terminal:

```bash
ros2 launch environment_camera_bringup environment.launch.py
```

Keep both terminals running to use both cameras. Ctrl-C in either launch terminal
stops only that camera. The project environment launch includes the vendor
peripherals/launch/include/dabai_dcw.launch.py (orbbec_camera 1.5.11); it disables
unused IR/pointcloud outputs and retains vendor RGB/depth registration.
Arguments include camera_name (default environment), serial_number, usb_port,
color/depth width/height/fps. D405's original configuration is unchanged.

For a launch previously started in another terminal, identify its actual unit or
process group, command line and ownership before stopping it; never copy a historical
PID. Do not stop a whole robot service just to recover a camera unless separately
authorized. That service can run init_pose on restart.

## Data interfaces

| Stream | Wrist | Environment |
|---|---|---|
| RGB | /d405/wrist/color/image_rect_raw | /environment/rgb/image_raw |
| Depth | /d405/wrist/depth/image_rect_raw | /environment/depth/image_raw |
| RGB CameraInfo | /d405/wrist/color/camera_info | /environment/rgb/camera_info |
| Depth CameraInfo | /d405/wrist/depth/camera_info | /environment/depth/camera_info |

Both image types are sensor_msgs/msg/Image; intrinsics use sensor_msgs/msg/CameraInfo.
This hardware publishes RGB rgb8, depth 16UC1; wrist 848x480, environment 640x360.
Wrist frames are wrist_color_optical_frame / wrist_depth_optical_frame;
environment registered RGB/depth use environment_color_optical_frame.
The measured receive rates and limitations are in the dated report, not a 30 FPS guarantee.

CameraInfo dimensions and frames were checked against images. Rectified D405 RGB
uses P with zero distortion for geometry, as in the existing handeye collector.
DaBai has vendor RGB-depth registration enabled; no cross-camera registration or
new calibration was performed. Vendor source scales depth values to millimeters.
An independent distance calibration and D405 depth scale remain unverified.

Check live publication with bounded observations, for example:

```bash
timeout 10 ros2 topic hz /d405/wrist/color/image_rect_raw
timeout 10 ros2 topic hz /environment/rgb/image_raw
```

Topic hz adds a subscriber and its receive rate is affected by system load.
The record adapter reports receive frequency, duplicates, backwards stamps and gaps;
it does not claim exact driver drop counts. CameraRecordAdapter now isolates each
camera's paths, intrinsics, provenance and statistics. It preserves 16UC1 depth as PNG
and 32FC1 as float NPY, rejecting unsupported layouts rather than assuming depth encoding.

## Local dual-camera preview and recording

Use another JetRover terminal with the same environment:

```bash
python3 deployment/local/stage1_inspection.py \
  --output /home/ubuntu/zsy_projects/data/experiments/dual_camera_preview \
  --seconds 0 --camera-id wrist_rgb \
  --environment-camera-topic /environment/rgb/image_raw \
  --camera-pairing-basis host_receive_diagnostic \
  --camera-identities /home/ubuntu/zsy_projects/data/experiments/dual_camera_20261211/camera_identities.json \
  --sensor-record-hz 0.2 --preview-port 8765
```

seconds=0 is permitted only for a local preview without a server URL; Ctrl-C exits.
Pure indefinite preview now disables sampled RGB/depth file recording by default;
live buffers, FPS and CameraInfo remain available. Add --record-preview-sensors to
retain the previous sampled image saving. Bounded observation runs still record
at --sensor-record-hz as before.
Use a positive duration up to 600 seconds for bounded Observation capture.
Camera identity JSON above is the audited physical-device mapping saved outside Git;
verify/recreate it when devices or wiring change. Omitting it is allowed but leaves
physical identity evidence unspecified.

The preview follows the handeye collector's standard-library HTTP/JPEG mechanism,
binding only 127.0.0.1. No FastAPI or cloud server is needed. It displays fresh images,
receive FPS, ages, pairing and feedback validity. Feedback may be missing while camera
preview still works; do not substitute /controller_manager/servo_states.

On the Mac, first check port 8765 is unused, then keep this tunnel terminal open:

```bash
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:8765:127.0.0.1:8765 ubuntu@100.70.140.51
```

Open [local preview](http://127.0.0.1:8765/). Ctrl-C stops the tunnel independently.
If 8765 is occupied, select a different local port and corresponding browser URL;
do not kill an unidentified listener. Stop the collector separately with Ctrl-C.

A valid ResearchObservation additionally requires fresh complete six-servo feedback.
The current authorized read-only candidate is a transient runtime arrangement,
not a permanent deployment. Do not start another RRC owner or restart robot bringup
to obtain feedback without the appropriate on-site authorization.

## Time evidence, degradation and recovery

The same bounded nearest-neighbor pairing helper is used by R1.7 source collection
and the research inspection client. Environment history is eight frames; default
camera window 50 ms, wrist/feedback receive guard 20 ms, maximum age 0.5 s.
Source timestamps are retained. Host-receive diagnostic pairing is explicit and
does not set camera_time_semantics_verified=true or claim hardware synchronization.
The strict source-clock path remains the default. The cloud camera adapter requires
a separate allow_host_receive_diagnostic opt-in for diagnostic dual inputs;
the formal /v1/infer execution gate is unchanged. Cloud validation was not run with
AutoDL off.

When environment frames stop, fresh wrist/feedback observations may degrade to one
wrist image with a reason. Old environment images are never substituted. Duplicate
or reversed source stamps clear the bounded history and are recorded. In preview,
missing/stale images return 503 rather than serving a historic frame as current.

After reconnect/reboot: check actual USB identities and processes, load the environments,
inspect package prefixes and existing publishers, then start only missing cameras.
Transient feedback/preview processes and tunnels do not survive reboot. Existing
factory boot behavior is unchanged and may already launch DaBai; do not assume all
camera drivers are absent after reboot. Do not blindly restart full bringup.

## Software checks

```bash
PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -p no:cacheprovider \
  deployment/local/tests/test_dual_camera_integration.py \
  deployment/local/tests/test_inspection_pi05_compat.py \
  cable_robot_vla/test/test_real_observation.py \
  cable_robot_vla/test/test_real_sensor_quality.py \
  cable_robot_vla/test/test_real_node_ros.py
```

These tests do not connect VLA actions to an actuator. FastAPI-based server tests
belong in the existing cloud environment; a missing FastAPI on JetRover does not
mean local camera preview or HTTP client transport is unavailable.


## Optional bounded observation pairing

The stable default remains --feedback-pairing-policy latest. For bounded local
observation capture, add --feedback-pairing-policy bounded_wait: each original
approximately 0.5-second candidate may process adjacent callbacks for at most
120 ms. All 20 ms wrist/feedback, 50 ms camera and 0.5 s age checks remain.
Latest invalid/faulted feedback blocks capture; older valid data cannot hide it.
Candidate slots and internal checks are reported separately.

[Performance measurements and reproducible comparisons](../docs/real_operation/DUAL_CAMERA_PERFORMANCE.md)
show higher throughput and fresher state, with increased added wait, camera skew
and single-wrist fallback. This is an explicit option, not a universal performance
or hardware-synchronization guarantee. No RRC/camera driver settings were changed.
