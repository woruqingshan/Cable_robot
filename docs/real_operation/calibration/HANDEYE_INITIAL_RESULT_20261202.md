# JetRover D405 hand-eye calibration: initial result (2026-12-02)

## Scope and provenance

**Status: SOFTWARE_SOLVED / INTERNAL_VALIDATION_PASS_WITH_LIMITATIONS / PHYSICAL_ACCURACY_UNVERIFIED.** This is the first candidate for `T_link4_camera`, mapping points from `wrist_color_optical_frame` into the camera mounting link `link4`. It is not a measured global robot pose, a physically calibrated joint model, or permission to execute robot actions.

The operator confirmed that the printed checkerboard did not move during collection. The measured square side is **24 mm**, with 9×6 internal corners. Fourteen accepted samples were collected in sequence; a driver restart split them into `handeye_session_002` (original samples 1–7) and `handeye_session_003` (original samples 8–14). Both source directories remain intact. A copy with sample IDs 1–14 and per-sample origin hashes is stored outside Git at:

`/home/ubuntu/zsy_projects/data/calibration/handeye_session_002_003_merged/`

`merge_provenance.json` and `source_manifests/` preserve the mapping. Both sessions have matching board configuration, D405 `CameraInfo` projection matrix (848×480 rectified RGB), optical frame, expanded URDF and nominal servo conversion configuration. RGB PNG hashes and the existing sample quality checks passed for all 14. The solve uses the recorded real six-Pulse feedback converted to **nominal**, not physically calibrated, joint angles.

## Initial camera-to-link4 transform

The existing offline solver selected OpenCV Horaud by its held-out fixed-board consistency. `T_link4_camera` is:

```text
[[ 0.05039135,  0.99670316,  0.06358878, -0.07235570],
 [-0.99872271,  0.05005312,  0.00690189,  0.00025326],
 [ 0.00369632, -0.06385535,  0.99795232,  0.09452127],
 [ 0.00000000,  0.00000000,  0.00000000,  1.00000000]]
```

Translation in `link4` axes: **[-72.36, 0.25, 94.52] mm**. Rotation quaternion `xyzw`: **[-0.02442, 0.02067, -0.68875, 0.72429]**. The complete precision values are in `calibration.json`; downstream code should read that file or an explicitly reviewed copy, rather than rounded numbers in this document.

## Validation and limits

- The 11 solve poses and 3 held-out poses pass the solver's rotation-diversity check (maximum relative rotation 29.76°, second-axis singular-value ratio 0.542). Held-out fixed-board consistency: translation RMS **3.53 mm**, rotation RMS **0.56°**.
- Predicting the three held-out images' checkerboard corners from the fitted transform and fixed-board pose gives **6.90 px RMS** across sample RMS values; the worst held-out sample is `sample_0007` at **11.00 px RMS**. This is different from each image's own PnP reprojection error.
- Fitting on Session 002 and checking Session 003 yields **6.41 mm / 1.26° RMS** fixed-board inconsistency; the reverse yields **6.72 mm / 0.84° RMS**. These are internal consistency metrics, not absolute camera-position error bounds.
- `sample_0013` (source `_003/sample_0006`) is a possible outlier. Removing it changes the all-sample Horaud translation estimate by about **4.0 mm**. It has **not** been deleted or excluded from the official initial result.
- The data contain no independently surveyed `T_base_target` or physically calibrated joint angles. Thus they cannot establish millimetre-level absolute accuracy. Printed board planarity, camera pose estimation, and nominal FK remain possible contributors to residual error; the operator-confirmed stationary board is not treated as a suspected motion source.

Formal output: `/home/ubuntu/zsy_projects/data/calibration/handeye_session_002_003_merged/results/solve_20261202T052218Z/` (`calibration.json`, `calibration.yaml`, `report.json`, `validation_report.json`). Files remain outside Git with raw images.

| File | SHA-256 |
| --- | --- |
| `calibration.json` | `0d96135a10fc2a800d6b0f9ef33b4a25d47e3a49301da15751de6654e501e528` |
| `report.json` | `e391baf7f7abf80ab55d0066369b0a657f13bade18e75283a2aa060f8d164e78` |
| `validation_report.json` | `fe1ab087f60a15c73f171b7baf11777a8dd361c1af76f3282ad896e9941ae8b0` |
| `merge_provenance.json` | `dcb2dd55cba8bfcadf249ffb9346e7d8734770bbd461853ddb804c508ea3ea4f` |

The next development task is to integrate real six-servo readback into the vendor's single RRC owner while preserving existing arm and chassis control. Only after that control/feedback path is verified should the unplugging expert program collect robot data. Real Pulse feedback alone does not certify physical joint pose or chassis world pose.
