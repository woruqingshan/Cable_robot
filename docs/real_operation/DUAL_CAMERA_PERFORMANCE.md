# Dual-camera observation performance — 2026-12-11

## P0: preserved historical baseline

Source: Git 5e2c8e9b53617957d0f01c095b973fef6a9d5479, DUAL_CAMERA_20261211.md and its committed summary. Historical run loaded the source hashes recorded there, not necessarily the final commit.

| Metric | Historical result |
|---|---:|
| Duration (s) | 360.14382773500006 |
| Scheduled candidates | 708 |
| Valid observations | 537 |
| True dual observations | 526 |
| Single-wrist fallback | 11 |
| All-candidate dual ratio | 0.7429378531073446 |
| Eligible dual ratio | 0.9795158286778398 |
| Image/state skew rejections | 169 |
| Startup missing input | 2 |
| Dual skew mean (ms) | 12.68128711977173 |
| Dual skew P95 (ms) | 33.51997624992009 |
| Wrist/state skew P95 (ms) | 16.5591929999664 |
| Raw completeness | 3579/3579 |
| Wrist RGB Hz | 23.158547125332813 |
| Environment RGB Hz | 23.79697572458106 |
| CPU mean (%) | 49.85303496900577 |
| CPU max (%) | 89.36708860759494 |

Confirmed: many image/state pairing rejections and occasional long image intervals. Candidate causes: asynchronous phase, callback scheduling, image conversion/PNG, recording/JPEG load and shared USB ancestry. A causal RRC latency increase due to the environment camera is NOT_PROVEN. No driver/protocol/feedback-frequency changes are authorized.

## Plan and fixed comparisons

A/B/C: 60 seconds each, same source and settings, 10 Hz existing feedback, 0.2 Hz sampled sensor recording and nominal 0.5-second Observation slots. A wrist only/no preview; B both/no preview; C both plus a controlled 2 Hz HTTP preview reader on a separate loopback port. Pause the original preview during tests and restore it afterward. Then compare unmodified and optimized 180-second C windows. Preserve every slot, rejection, original timestamp and source identity. The passive feedback monitor is reused without opening RRC. No USB causality claim from a single short ordered trial.

## P1/P2: source findings and controlled baselines

The unmodified collector uses only its latest feedback report at each approximately 0.5-second slot, then encodes both RGB PNGs and serializes/saves on the same main thread. Its host receive timestamps are callback-entry times, not independent transport-arrival or exposure times. The separate passive monitor reuses vendor monitor_readonly.Monitor and source read-start/response timestamps. It does not open the serial device or send commands. Source group-end intervals and monitor receive intervals are reported separately.

| Group | Raw complete/reports | Valid read mean/P95/max ms | Source group interval P95 ms | CPU mean % | Valid/candidates | Dual |
|---|---:|---:|---:|---:|---:|---:|
| A_wrist_only | 574/574 | 2.709/3.61/8.505 | 103.646 | 39.15 | 110/115 | 0 |
| B_dual_no_preview | 582/582 | 2.748/3.724/6.508 | 103.235 | 47.99 | 83/115 | 81 |
| C_dual_preview | 600/600 | 2.682/3.531/7.161 | 102.679 | 48.79 | 98/116 | 97 |
| before_180 | 1792/1792 | 2.72/3.628/10.463 | 103.146 | 49.02 | 277/352 | 270 |

A/B/C are single ordered 60-second samples, not randomized causal estimates. Configured feedback frequency stayed10Hz; source report intervals remained about100ms and all received groups were complete, with no read errors in those three windows. Discovery/startup means report count divided by full window is not a precise device polling-rate estimate. No evidence here justifies USB or RRC-driver optimization. The separate source-to-monitor callback P95 values and camera receive-gap counters are in the results.

The subsequent 180-second original-code C run yielded277 valid and270 dual observations from352 candidates, with75 skew rejections (dual throughput1.50/s). These are the primary same-duration before figures.

Independent20-second cProfile sample (not part of timing comparisons):64 encode_rgb calls consumed4.002s cumulative, including3.827s zlib.compress. The28 research_images calls consumed3.755s, about134ms/call. spin_once cumulative time includes callback waiting and must not all be called CPU work. This establishes blocking encoding load but does not individually prove the cause of every missed pair.

A small offline lossless PNG comparison used three recorded observations, both cameras, byte-for-byte decoded RGB equality and the unchanged protocol validator. OpenCV compression1 was about20–25% faster with smaller files, while compression3 was slower. This alternative is recorded but not integrated: isolate the scheduling change first, retain the existing encoder and image identity pipeline. No image quality, resolution or depth precision was reduced.

## P3: retained minimal changes

- New `ObservationSchedule` records one candidate per original approximately0.5s slot.
  The `latest` policy remains the default and has no added wait. Explicit
  `--feedback-pairing-policy bounded_wait` allows a candidate to process adjacent
  ROS callbacks for at most120ms before accepting a pair; an over-budget pair is
  rejected. No valid feedback history is substituted: every check selects the newest
  report and rechecks the current status, fault flags, sequence, receipt age and
  completeness. Newer invalid raw reports cannot be hidden by an older embedded
  status report. Consumed feedback and bounded-mode wrist frames cannot be reused.
- Temporary failed checks remain in the same slot. Metrics distinguish candidate
  slots, internal checks and final rejection reasons. Slots still open at the
  original cadence; the last pending slot is finalized at the end of a finite run.
  Normalized valid/dual observations per second are the primary comparison, not
  success ratio alone.
- The20ms wrist/state,50ms camera and0.5s input age limits and source headers are
  unchanged. Host receipt timestamps remain diagnostic, not exposure synchronization.
  Existing strict source-clock collection and single-wrist protocol paths are retained.
- Pure `--seconds0` preview now disables sampled RGB/depth recording by default.
  It keeps live buffers, FPS and CameraInfo but avoids continuing PNG/NPY writes.
  `--record-preview-sensors` restores the previous sampled sensor saving behavior.
  Bounded observation runs still record at the configured rate in all comparisons.
- CameraInfo events now carry camera ID/device identity; the optional dual-camera
  ROS node also explicitly identifies its wrist recorder.
- Source timestamp reversal recovery was not redesigned. A lower timestamp alone
  cannot establish a genuine device restart. Future work should bind an explicit
  verified camera session reset to buffer reset, retaining replay/reordering protection.

## P4: quantitative decision

The main same-duration C comparison uses identical hardware, driver settings,10Hz
feedback,0.2Hz sensor recording, image dimensions/encoding and controlled2Hz HTTP
preview requests. Original collector byte hashes are frozen in the before results;
new runs freeze their actual source hashes. Later final edits only correct the
last rejection label and wrist CameraInfo ID; final tests and a final smoke cover them.

| Metric | Original180s | bounded_wait180s |
|---|---:|---:|
| Candidate slots |352|353|
| Valid observations |277|329|
| True dual observations |270|300|
| Valid/s |1.539|1.828|
| True dual/s |1.500|1.667|
| All-candidate dual ratio |76.70%|84.99%|
| Wrist/state skew rejections |75|24|
| Single-wrist fallback |7|29|
| Feedback age at construction P95 |122.53ms|98.36ms|
| Wrist age at construction P95 |123.12ms|99.37ms|
| Dual skew P95 |28.96ms|38.22ms|
| CPU mean |49.02%|49.05%|

This is an18.8% valid-throughput and11.1% dual-throughput increase in that window,
with essentially unchanged whole-system CPU. It does not consistently achieve the
90% all-candidate goal and it increases camera-pair skew and fallback frequency.
All accepted camera pairs still meet50ms; status/feedback validity is not relaxed.

Same-code60s verification: `latest` gives90 valid/88 dual/115 candidates;
a subsequent `bounded_wait` run gives110/103/115, i.e.1.50→1.83 valid/s and
1.47→1.72 dual/s. A separate initial bounded trial gives110/104/115. These repeats
support a throughput benefit, while their different ratios also show phase and
finite-window variability. The two short optimized ratios are90.43% and89.57%;
they must not replace the84.99% primary180s result.

Added wait is explicit: accepted wait Mean/P95/Max in the180s optimized run is
12.79/91.14/115.83ms. PNG/schema/serialization/file construction still averages
167.06ms (P95 186.29ms); the encoding bottleneck was not solved. Failed internal
checks (2133 in that run) are not new candidate slots and are retained in metrics.

The original5e2c8e9 collector did not directly measure full build completion latency.
A matched instrumented60s `latest` run measured build mean172.44ms and feedback
age at completion mean228.81ms/P95 269.67ms. Its bounded60s counterpart measured
167.69ms and213.48ms/P95 270.12ms. Completion age tails are essentially unchanged,
rather than proven uniformly lower; optimized180s feedback/wrist completion ages
max out at357.35/358.35ms. No reused feedback, wrist or environment source frame was
found in any observation run.

**Decision:** retain bounded_wait as an explicit opt-in, preserve latest as the
stable default, and retain the small preview/CameraInfo fixes. The measured
throughput/freshness benefit is useful, but the worse dual-camera skew/fallback and
the added wait are real tradeoffs. Do not claim all performance targets were met.

## P5: evidence, usage, limits and future work

[Aggregate metrics](experiments/dual_camera_performance_20261211/summary.json)
contain A/B/C, original180s, optimized180s, matched latest60s and two optimized60s
windows, per-servo transaction timings, source group intervals, monitor receive
intervals, CPU, candidate counts, reasons, reuse counts and frozen source identities.
Raw observations, profiles, logs and complete slot traces remain outside Git at:

`/home/ubuntu/zsy_projects/data/experiments/dual_camera_performance_20261211/`

The existing `patches/jetrover_vendor_feedback/monitor_readonly.py` is reused by the
passive benchmark wrapper; no serial handle, driver parameter or robot command was
added. All controlled windows had complete received feedback and no read errors.
Kernel USB/uvc error/reset/disconnect filtering over the task window returned no
matching events. That is negative evidence in short static tests, not a proof of
absence of all USB contention or long-term reliability.

To repeat a bounded run, after the documented environment setup and with one owner
per camera and the existing authorized feedback driver:

```bash
python3 deployment/local/benchmark_camera_performance.py \
  --output /home/ubuntu/zsy_projects/data/experiments/performance_repeat \
  --label bounded_dual --seconds 180 --environment --preview --optimized
```

This wrapper uses preview port8766 and a controlled2Hz reader. It never starts,
stops or switches a camera or RRC driver; arrange A/B/C lifecycle separately using
the camera runbook and pause other preview/collector processes for valid comparisons.
For the default-policy control omit `--optimized`. Never reuse an existing label's
output directory. Ordinary bounded inspection adds only
`--feedback-pairing-policy bounded_wait`; omit it to keep the original latest policy.

Final checks:139 targeted/regression tests pass; cable_robot_vla incrementally builds.
Tests cover current invalid/faulted feedback overriding old valid data, future/stale
receipts, monotonic consumption, bounded acceptance, slot accounting, source-clock
and single-camera compatibility, preview persistence, independent camera identities
and explicit CameraInfo provenance. The final 10-second smoke produced16 observations from16 slots with no errors after
minor diagnostic fixes. Both cameras and loopback preview on8765 were restored;
preview sampled PNG/NPY count remained0 and current feedback was valid. Across the
controlled windows, driver queue-drop and invalid-cycle counter deltas were0. The
cumulative invalid counter remained1 from before these windows, not a new failure.
No robot control driver was switched.

Limitations: single ordered finite windows, changing image content/thermal/system
load, callback receipt versus actual transport arrival/exposure still unverified,
no AutoDL or end-to-end network/model inference. No spatial calibration, motion,
R2/R3 changes or permanent startup changes were performed.

Future priorities: measure transport-to-callback latency directly; separate bounded
encoding work from ingestion if needed; evaluate the lossless PNG alternative in
end-to-end trials; investigate a shared within-budget environment-frame grace
period or joint pair selection to reduce fallback. Do not solve these by increasing
RRC frequency, loosening age/skew checks or treating old sensor values as current.
