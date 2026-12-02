# JetRover D405 hand-eye calibration: software and operator procedure

2026-12-02 update: on-site manual motion, six-Pulse readback, and D405 hand-eye capture produced 14 accepted samples across `handeye_session_002` and `_003`. A merged, provenance-preserving session and initial `T_link4_camera` result are available. See the [initial result and validation limits](../../docs/real_operation/calibration/HANDEYE_INITIAL_RESULT_20261202.md). The run-specific service names below are historical; inspect current processes before any hardware operation.

## Current boundary

The D405 is confirmed mounted on `link4`. The hand-eye unknown is `T_link4_camera`, mapping the color optical camera frame into `link4`; the sample equation is `T_base_link4 · T_link4_camera · T_camera_target = T_base_target`. FK uses joints 1–4 of the actual expanded URDF. Joint 5 and gripper ID10 remain in the raw sample but must not be inserted into the camera mounting transform. All six nominal angles come from the existing vendor configuration and raw diagnostic pulses. These are **not physically calibrated joint angles**. The computed transform is a research candidate, not a certified physical calibration or permission to execute model actions.

The collector has no motion publisher, service client, torque command or serial client. It subscribes to D405 RGB, optional depth, CameraInfo, and the research feedback raw/status topics. On 2026-12-01, after a JetRover reboot, the vendor `ros_robot_controller` again exclusively owned `/dev/rrc`; the research feedback service was inactive and its raw/status topics absent. The project overlay contains `handeye_calibration`, but no capture was run. Do not start the research feedback process simultaneously with the vendor driver.

**Teach + C capture has now been exercised on the real robot, but physical calibration accuracy is unverified.** In vendor mode, Teach `SET`/Jog publishes `/servo_controller`; `controller_manager` and `ServoManager` relay it to `/ros_robot_controller/bus_servo/set_position`, which the vendor driver subscribes to. The accompanying `/controller_manager/servo_states` is a target cache, not physical feedback. In research feedback mode, `readback_maintenance=true` deliberately removes the traditional low-level motion subscription. The opt-in [Motion/Feedback API](../../docs/real_operation/MOTION_FEEDBACK_API.md) provides a separate local authorization path and uses the existing real-feedback bus worker; the historical hashed A→B→A mode remains separate. The next deployment target is a single-owner vendor driver that retains its control paths while publishing real six-Pulse feedback.

The dedicated `teach_research_cli` keeps `SET`, `STEP`, `DUR` and Jog syntax. It initializes Jog from the driver's actual six-Pulse snapshot and distinguishes accepted, serial-sent, real-feedback-reported and failed commands; `REPORTED` alone does not prove the arm has settled. The single research driver executes locally authorized commands in its existing feedback/serial transaction queue. Do not attach the shared `/servo_controller` topic directly to that writer: it has unrelated vendor publishers. The capture CLI remains read-only and independent. Review the actual Pulse limits and grant fresh on-site approval for this boot's driver switch and small motion before use. Details, startup commands and STOP behavior are in the [Motion/Feedback API](../../docs/real_operation/MOTION_FEEDBACK_API.md).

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

After the separate on-site driver and motion approval, the **on-site operator** moves the arm with `teach_research_cli`, checks `STABLE` and live six-Pulse feedback, then types `C` and Enter in the collector. A rejected capture prints a reason and contributes no valid sample. `Q` ends collection. Do not automate motion from the collector. Collect 25–30 valid poses spanning reachable distances, pitch, modest base rotation and combinations, while board and robot base stay fixed. Reserve independent validation poses. Five-DOF reachability constraints govern actual choices.

For the first on-site session, capture only 3–5 distinct stable poses. Inspect every sample's lossless RGB, detected corner order and reprojection error, six raw feedback Pulse, nominal FK, time skew, manifest and data paths before collecting the full 25–30. Keep the board and base fixed; reject blurred, stale or near-duplicate views. The collector's `C` is valid only after the separate Motion API reports stable real feedback. A solved transform remains nominal until independent physical validation.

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
