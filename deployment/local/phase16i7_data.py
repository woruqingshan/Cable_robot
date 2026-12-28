"""Read-only I7 feedback recorder and per-stroke analysis."""
import argparse
import gzip
import json
from pathlib import Path
import time

import numpy as np
from deployment.local.phase16i7 import checked_request, quality
from deployment.local.phase16i6_analysis import analyze, encode, summarize
from deployment.local.phase1_supervised import digest, require


def record(root):
    from deployment.local.phase15_feedback import Stream
    import rclpy
    with (root / "probe").open("x", buffering=1) as output:
        rclpy.init()
        node = rclpy.create_node("i7_observer")
        try:
            stream = Stream(node)
            for i in range(10000):
                row = stream.next(timeout=.45 if i else 5)
                print(json.dumps([time.monotonic_ns(), *row]), file=output)
        except rclpy.executors.ExternalShutdownException:
            if rclpy.ok():
                raise
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


def snapshots(root):
    """Keep high-bandwidth image callbacks off the verified feedback executor."""
    import rclpy
    from sensor_msgs.msg import Image
    from rclpy.qos import qos_profile_sensor_data as qos
    from deployment.local.phase16i7_static import TOPICS, rgb
    from deployment.local.phase16_live import stamp
    import cv2
    latest = {}
    trigger = root/"snapshot"
    rclpy.init()
    node=rclpy.create_node("i7_state")
    try:
        for name, topic in TOPICS.items():
            def capture(msg, key=name):
                latest[key] = time.monotonic_ns(), stamp(msg), msg
            node.create_subscription(Image, topic, capture, qos)
        deadline=time.monotonic()+2400
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            if trigger.exists() and latest.keys()==TOPICS.keys():
                with (root/"probe").open("rb") as f:
                    f.seek(max(0,f.seek(0,2)-2048))
                    lines=f.readlines()
                if not lines or not lines[-1].endswith(b"\n"):
                    continue
                row=json.loads(lines[-1])[1:]
                name = trigger.read_text().strip().strip(chr(34))
                folder = root/name
                times = {}
                for key, (t, s, msg) in latest.items():
                    require(cv2.imwrite(str(folder/(key+".png")), rgb(msg)[:,:,::-1]), "state image")
                    times[key] = dict(received_ns=t, camera_ns=s, delta_ms=(t-row[2])/1e6)
                (folder/"snapshot.json").write_text(json.dumps(dict(images=times, feedback=row)))
                trigger.unlink()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def records(path, offset):
    with path.open("rb") as src:
        src.seek(offset)
        if offset:
            src.readline()
        return [json.loads(line) for line in src if line.endswith(b"\n")]


def analyze_stroke(tr, root, label, out, offsets=None):
    folder = root / label
    events = [json.loads(line) for line in (folder/"events.jsonl").read_text().splitlines()]
    def one(name):
        row, = [e for e in events if e["event"] == name]
        return row
    plan = json.loads((root/(label+"-pre")/"plan.json").read_text())
    request = plan["request"]
    checked_request(request)
    require(request["suite"] == [label] and one("approved")["plan_sha"] == digest(plan),
            "plan mismatch")
    result = dict(label=label, plan_digest=digest(plan), request=request, reference_pulses=request["strokes"][label]["reference"],
                  published=sum(e["event"]=="published" for e in events),
                  settled=any(e["event"]=="settled" for e in events),
                  complete=any(e["event"]=="complete" for e in events),
                  final_event=events[-1]["event"], quality="insufficient")
    out.mkdir(parents=True, exist_ok=True)
    if result["settled"]:
        require(result["published"] == 1 and one("echo")["positions"] == one("forwarded")["positions"],
                "command mismatch")
        try:
            offsets = offsets or {}
            tags = records(root/"tag.jsonl",offsets.get("tag.jsonl",0))
            probe = np.array(records(root/"probe",offsets.get("probe",0)))
            sent = one("published")["sent_ns"]
            end = one("settled")["mono_ns"]
            if not len(probe) or not np.any((probe[:, 3] >= sent-2e9) & (probe[:, 3] <= end+3e9)):
                raise ValueError("short feedback window")
            row, trace = analyze(tr, root, folder, tags, probe)
        except FileNotFoundError as exc:
            result["measurement_error"] = "missing " + Path(exc.filename).name
        except ValueError as exc:
            if not str(exc).startswith(("short endpoint ", "unstable endpoint", "short feedback window")):
                raise
            result["measurement_error"] = str(exc)
            if "endpoint" in str(exc):
                s=one("settled")["mono_ns"]
                late=probe[(probe[:,3]>s+5e8)&(probe[:,3]<=s+1.8e9)]
                if len(late)>=10 and np.all(np.diff(late[:,1])==1):
                    plan_row=one("validated")["plan"]
                    p,q,g=map(np.array,(plan_row["start"],plan_row["pulse"],plan_row["goal"]))
                    end=np.rint(np.median(late[:,4:],axis=0)).astype(int)
                    result.update(summarize(tr,p,q,g,end),start=p,goal=q,end=end,settled_s=(s-sent)/1e9,
                                  start_fk=tr.fk(p),end_fk=tr.fk(end),reference=g,feedback_only=True)
        else:
            row.pop("times_ns")
            fk = tr.ik.tcp(np.array(row["ik_rad"]))
            norm = np.linalg.norm
            d, v = row["cmd"], row["fb"]
            axis = d / norm(d)
            angle = np.degrees(np.arccos(np.clip(axis @ v / norm(v), -1, 1))) if norm(v) else None
            result.update(row, quality=quality(row), continuous_fk=fk,
                          quantization_mm=norm((fk-row["target_fk"])[:3, 3])*1000,
                          tracking_mm=norm((row["end_fk"]-row["target_fk"])[:3, 3])*1000,
                          off_axis_mm=norm(v-axis*(axis @ v)), direction_deg=angle)
            with gzip.open(out/(label+".json.gz"), "wt") as f:
                json.dump(trace, f, default=encode, allow_nan=False)
    (out/(label+".json")).write_text(json.dumps(result, default=encode, indent=2, allow_nan=False)+"\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--analyze", metavar="LABEL")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--snapshots", action="store_true")
    args = parser.parse_args()
    if args.analyze:
        from deployment.local.analyze_phase12_drift import rig
        print(analyze_stroke(rig(), args.root, args.analyze, args.out or args.root/"metrics")["quality"])
    elif args.snapshots:
        snapshots(args.root)
    else:
        record(args.root)
