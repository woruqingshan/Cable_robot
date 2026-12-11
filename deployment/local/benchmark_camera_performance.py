"""Bounded read-only performance experiment; no device/control lifecycle operations."""
import argparse
from collections import Counter, defaultdict
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import threading
import time
import urllib.request

import rclpy
from patches.jetrover_vendor_feedback.monitor_readonly import Monitor, percentile


def distribution(values):
    values = [float(x) for x in values]
    return None if not values else dict(count=len(values), mean=sum(values)/len(values),
        p50=percentile(values,.5), p95=percentile(values,.95), max=max(values))


class PerformanceMonitor(Monitor):
    def __init__(self):
        super().__init__()
        self.per_id = defaultdict(list)
        self.source_ends = []
        self.callback_delays_ms = []
        self.first_status = None

    def raw(self, message):
        super().raw(message)
        report = json.loads(message.data)
        channels = report.get("channels", [])
        for row in channels:
            start, end = row.get("read_started_at_ns"), row.get("response_received_at_ns")
            if start is not None and end is not None and not row.get("error"):
                self.per_id[str(row["servo_id"])].append((end-start)/1e6)
        if report.get("complete") and channels and all(r.get("response_received_at_ns") for r in channels):
            end = max(r["response_received_at_ns"] for r in channels)
            self.source_ends.append(end)
            self.callback_delays_ms.append((time.monotonic_ns()-end)/1e6)

    def status(self, message):
        super().status(message)
        if self.first_status is None:
            self.first_status = self.latest_status


def cpu_values():
    row = [int(x) for x in Path("/proc/stat").read_text().splitlines()[0].split()[1:]]
    return sum(row), row[3]+row[4]


def preview_reader(port, stop, counts):
    base = "http://127.0.0.1:"+str(port)
    while not stop.is_set():
        start = time.monotonic()
        for suffix in ("/wrist.jpg", "/environment.jpg", "/status.json"):
            try:
                with urllib.request.urlopen(base+suffix, timeout=2) as reply:
                    counts["bytes"] += len(reply.read())
                    counts["ok"] += 1
            except Exception:
                counts["errors"] += 1
        stop.wait(max(0., .5-(time.monotonic()-start)))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--seconds",type=float,default=60.)
    p.add_argument("--label",required=True)
    p.add_argument("--environment",action="store_true")
    p.add_argument("--preview",action="store_true")
    p.add_argument("--optimized",action="store_true")
    args = p.parse_args()
    if not 10 <= args.seconds <= 600 or args.preview and not args.environment:
        p.error("bounded duration and dual camera preview required")
    root = args.output/args.label
    root.mkdir(parents=True,exist_ok=False)
    repo = Path(__file__).resolve().parents[2]
    cmd = ["python3",str(repo/"deployment/local/stage1_inspection.py"),
           "--output",str(root/"observations"),"--seconds",str(args.seconds),
           "--camera-id","wrist_rgb","--max-receive-pair-skew-s",".02",
           "--sensor-record-hz",".2"]
    if args.environment:
        cmd += ["--environment-camera-topic","/environment/rgb/image_raw",
                "--camera-pairing-basis","host_receive_diagnostic",
                "--camera-identities","/home/ubuntu/zsy_projects/data/experiments/dual_camera_20261211/camera_identities.json"]
    if args.preview:
        cmd += ["--preview-port","8766"]
    if args.optimized:
        cmd += ["--feedback-pairing-policy","bounded_wait"]
    source = {str(f.relative_to(repo)):sha256(f.read_bytes()).hexdigest()
              for f in [Path(__file__), repo/"deployment/local/stage1_inspection.py"]}
    log = (root/"collector.log").open("w")
    proc = subprocess.Popen(cmd,cwd=repo,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init()
    monitor = PerformanceMonitor()
    stop = threading.Event()
    counts = Counter()
    reader = None
    if args.preview:
        reader = threading.Thread(target=preview_reader,args=(8766,stop,counts),daemon=True)
        reader.start()
    started = time.monotonic()
    previous = cpu_values()
    last_resource = started
    resources = []
    try:
        while time.monotonic()-started < args.seconds:
            rclpy.spin_once(monitor,timeout_sec=.02)
            now = time.monotonic()
            if now-last_resource >= 1:
                current=cpu_values()
                total,idle=current[0]-previous[0],current[1]-previous[1]
                previous=current;last_resource=now
                mem={r.split(":")[0]:int(r.split()[1]) for r in Path("/proc/meminfo").read_text().splitlines()
                     if r.startswith("MemAvailable:")}
                resources.append(dict(at=now,cpu_busy=1-idle/total if total else 0,
                                      available_memory_kib=mem["MemAvailable"]))
    finally:
        elapsed=time.monotonic()-started
        stop.set()
        if reader:reader.join(timeout=3)
        monitor.destroy_node();rclpy.shutdown()
    proc.wait(timeout=15);log.close()
    if proc.returncode:
        raise RuntimeError("collector failed: "+(root/"collector.log").read_text()[-2000:])
    metrics_file=next((root/"observations").glob("run_*/metrics.json"))
    m=json.loads(metrics_file.read_text())
    observations=m["observations"]
    candidates=len(observations)+sum("observation_error" in row for row in m["errors"])
    paired=sum(row.get("status")=="paired" for row in m["pairing_samples"])
    feedback_sequences=[];wrist_stamps=[];env_stamps=[]
    for f in sorted(metrics_file.parent.glob("observation_*.json")):
        data=json.loads(f.read_text())
        feedback_sequences.append(data["feedback_report"]["sequence"])
        for image in data["images"]:
            (env_stamps if image["camera_id"]=="environment_rgb" else wrist_stamps).append(image["stamp"]["nanoseconds"])
    slots=m.get("scheduling",{}).get("slots",[])
    if slots:candidates=len(slots)
    summary=dict(label=args.label,seconds=args.seconds,monitor_elapsed_s=elapsed,command=cmd,
        source_sha256=source,collector_source=m.get("source_identity"),
        candidate_count=candidates,valid=len(observations),dual=paired,
        valid_per_s=len(observations)/args.seconds,dual_per_s=paired/args.seconds,
        all_candidate_dual_ratio=paired/candidates if candidates else 0,
        errors=dict(Counter(row.get("observation_error",row.get("sensor_error","other")) for row in m["errors"])),
        dual_skew_s=distribution(row["camera_to_camera_skew_s"] for row in m["pairing_samples"] if row.get("status")=="paired"),
        wrist_feedback_skew_s=distribution(row["timing"]["receive_pair_difference_s"] for row in observations),
        feedback_age_s=distribution(row["timing"]["feedback_receive_age_s"] for row in observations),
        image_age_s=distribution(row["timing"]["image_receive_age_s"] for row in observations),
        scheduling=m.get("scheduling"),timings=m.get("performance"),
        reused_feedback=len(feedback_sequences)-len(set(feedback_sequences)),
        reused_wrist=len(wrist_stamps)-len(set(wrist_stamps)),
        reused_environment=len(env_stamps)-len(set(env_stamps)),
        wrist=m["camera"]["streams"],environment=(m.get("environment_camera") or {}).get("streams"),
        raw=dict(reports=len(monitor.report_times),complete=monitor.complete,invalid=monitor.invalid,
                 observed_hz=len(monitor.report_times)/elapsed,sequence_errors=monitor.sequence_errors,
                 per_id_errors=dict(monitor.errors),read_latency_ms=distribution(monitor.latencies_ms),
                 per_id_latency_ms={k:distribution(v) for k,v in monitor.per_id.items()},
                 source_group_interval_ms=distribution((b-a)/1e6 for a,b in zip(monitor.source_ends,monitor.source_ends[1:])),
                 monitor_receive_interval_ms=distribution((b-a)/1e6 for a,b in zip(monitor.report_times,monitor.report_times[1:])),
                 source_end_to_callback_ms=distribution(monitor.callback_delays_ms),
                 first_status=monitor.first_status,last_status=monitor.latest_status),
        cpu=distribution(row["cpu_busy"] for row in resources),
        min_available_memory_gib=min((row["available_memory_kib"]/1024**2 for row in resources),default=None),
        preview_requests=dict(counts),physical_motion="NOT_RUN")
    (root/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    (root/"resources.json").write_text(json.dumps(resources)+"\n")
    print(json.dumps({k:summary[k] for k in ("label","valid","dual","candidate_count","valid_per_s","dual_per_s","errors")}),flush=True)


if __name__=="__main__":
    main()
