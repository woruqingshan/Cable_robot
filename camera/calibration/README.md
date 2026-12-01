# JetRover D405 hand-eye calibration: software and operator procedure

## Current boundary

The D405 is confirmed mounted on `link4`. The hand-eye unknown is `T_link4_camera`, mapping the color optical camera frame into `link4`; the sample equation is `T_base_link4 · T_link4_camera · T_camera_target = T_base_target`. FK uses joints 1–4 of the actual expanded URDF. Joint 5 and gripper ID10 remain in the raw sample but must not be inserted into the camera mounting transform. All six nominal angles come from the existing vendor configuration and raw diagnostic pulses. These are **not physically calibrated joint angles**. The computed transform is a research candidate, not a certified physical calibration or permission to execute model actions.

The collector has no motion publisher, service client, torque command or serial client. It subscribes to D405 RGB, optional depth, CameraInfo, and the research feedback raw/status topics. On 2026-12-01, after a JetRover reboot, the vendor `ros_robot_controller` again exclusively owned `/dev/rrc`; the research feedback service was inactive and its raw/status topics absent. The project overlay contains `handeye_calibration`, but no capture was run. Do not start the research feedback process simultaneously with the vendor driver.

**Teach + C capture is not yet operable.** In vendor mode, Teach `SET`/Jog publishes `/servo_controller`; `controller_manager` and `ServoManager` relay it to `/ros_robot_controller/bus_servo/set_position`, which the vendor driver subscribes to. The accompanying `/controller_manager/servo_states` is a target cache, not physical feedback. In research feedback mode, `readback_maintenance=true` deliberately removes the traditional low-level motion subscription. `UnifiedFeedbackNode` accepts only its dedicated reviewed command topic, and `MotionPolicy` permits only the previously hashed A→B→A plan, not arbitrary Teach targets. Teach's upstream publisher-subscriber check can still succeed because `controller_manager` remains subscribed, even when the research serial owner has no downstream motion path. A printed “SET complete” or Jog line cannot establish actual movement.

The smallest compatible change is an opt-in Teach calibration mode that retains `SET`, `STEP`, `DUR` and Jog syntax but sends requests through a dedicated, source-isolated research motion interface. The single research driver would execute approved commands in its existing feedback/serial transaction queue. Each request must be checked against a fresh complete six-channel raw snapshot, configured pulse limits, small per-command delta, duration and velocity bounds; the operator authorizes a bounded session, and any stale feedback, gate fault or failed stop closes permission. Teach must initialize Jog from real raw Pulse rather than `SYNC` or `/controller_manager/servo_states` cache. Do not attach the shared `/servo_controller` topic directly to the research writer: it currently has several unrelated vendor publishers. The capture CLI remains read-only and independent. Preserve the A/B capability as a separate path. Before enabling this design, review the exact authorization/source boundary, test rejection and fault behavior, incrementally build the affected ROS2 package, and obtain fresh on-site approval for the new boot's driver switch and small motion. No such approval or live motion occurred in this audit.

## Collector startup and capture

After the reviewed single-owner research feedback service is running and healthy, in separate JetRover terminals:

```bash
cd /home/ubuntu/zsy_projects/Cable_robot
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
source /home/ubuntu/zsy_projects/runtime/ros2_overlay/install/setup.bash
export PYTHONPATH="/home/ubuntu/zsy_projects/runtime/python:$PWD/workspace_analysis/src:$PYTHONPATH"
ros2 launch d405_bringup d405.launch.py
```

```bash
cd /home/ubuntu/zsy_projects/Cable_robot
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
source /home/ubuntu/zsy_projects/runtime/ros2_overlay/install/setup.bash
export PYTHONPATH="/home/ubuntu/zsy_projects/runtime/python:$PWD/workspace_analysis/src:$PYTHONPATH"
ros2 run handeye_calibration handeye_collect
```

The collector prompts for horizontal and vertical internal corners (defaults 9×6), **measured** square side in mm (default 10.0), mount link (confirmed `link4`), session name and data root. It validates all inputs and saves actual values in `manifest.json`. The default board is 10×7 squares, nominal pattern 100×70 mm. If measurements differ, enter the measured side. CLI overrides include `--corners-x 9 --corners-y 6 --square-mm 10.0 --camera-link link4 --session handeye_session_001 --data-root /home/ubuntu/zsy_projects/data/calibration --with-depth`. `--non-interactive` uses defaults; it does not capture automatically.

For SSH preview, forward the local-only HTTP port from a Mac terminal:

```bash
ssh -L 8765:127.0.0.1:8765 ubuntu@jetrover
```

Open `http://127.0.0.1:8765/` locally. This preview is diagnostic JPEG; saved RGB is lossless PNG.

The **on-site operator** moves the arm with the separately reviewed motion CLI, holds it still, then types `C` and Enter in the collector. A rejected capture prints a reason and contributes no valid sample. `Q` ends collection. Do not automate motion from the collector. Collect 25–30 valid poses spanning reachable distances, pitch, modest base rotation and combinations, while board and robot base stay fixed. Reserve independent validation poses. Five-DOF reachability constraints govern actual choices.

Per accepted sample, `samples/sample_NNNN/` contains RGB PNG, optional depth PNG, CameraInfo, original raw report/status, six Pulse values and nominal rad, conversion config hash, image/feedback host receive times, link4 FK, corner pixels, PnP `T_camera_target` and reprojection/stability checks. `expanded_urdf.urdf` and copied servo YAML freeze the computation sources. The receive-time skew gate is 100 ms, but **device exposure and servo acquisition times are not known**; this is not independently verified sensor synchronization. Depth unit is recorded as unknown.

## Offline solve on Mac

Copy the complete session outside the Git repository:

```bash
scp -r ubuntu@jetrover:/home/ubuntu/zsy_projects/data/calibration/handeye_session_001 ~/Downloads/
python3 -m venv /tmp/idc_handeye_solve
/tmp/idc_handeye_solve/bin/python -m pip install numpy==1.26.4 opencv-python-headless==4.10.0.84 PyYAML==6.0.2
cd /path/to/Cable_robot
/tmp/idc_handeye_solve/bin/python camera/calibration/solve.py ~/Downloads/handeye_session_001
```

The script checks sample identity, RGB checksum, frames and reprojection limit; rejects insufficient pose or rotation-axis diversity; makes a deterministic independent validation split; compares Tsai, Park and Horaud; reports fixed-board consistency and possible outliers; and writes `report.json`, `calibration.json`, `calibration.yaml` under the session `results/` directory. Output rotation is quaternion `xyzw`, translation is meters. Review outliers and independently check physical accuracy before deploying a transform. No ROS, robot or GPU is needed on Mac.

Software regression:

```bash
/tmp/idc_handeye_solve/bin/python -m pip install pytest==8.3.5
/tmp/idc_handeye_solve/bin/python -m pytest -q camera/calibration/tests/test_handeye.py
```
