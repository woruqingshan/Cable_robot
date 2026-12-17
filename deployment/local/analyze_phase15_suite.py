"""Idempotent offline export from sealed raw events. No command or approval path."""
import argparse
import json
from collections import Counter
from hashlib import sha256
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from deployment.local.analyze_phase12_drift import rig
from deployment.local.phase1_supervised import digest
from deployment.local.phase1_trajectory import pose_error
from deployment.local.plot_phase14 import read_run, save


def load(p):
    return json.loads(p.read_text())


def channel_angle(x, goal, f):
    def vec(r):
        return np.rad2deg(Rotation.from_matrix(r[:3,:3] @ x[:3,:3].T).as_rotvec())
    a, b = vec(goal), vec(f)
    na, nb = map(float, map(np.linalg.norm, (a,b)))
    return dict(target_deg=na, actual_deg=nb,
        axis_error_deg=None if min(na,nb)<1e-6 else float(np.degrees(
            np.arccos(np.clip(a@b/(na*nb),-1,1)))))


def annotate(tr, stroke):
    x = np.array(stroke["fk0"])
    active, waits, delays, last = 0., [], [], None
    for s in stroke["steps"]:
        f = tr.ik.tcp(np.array(s["target_rad"]))
        row = np.array(s["rounded_fk"])
        s["quantization_m_rad"] = pose_error(f, row)
        if "sent_monotonic_ns" in s:
            sent = s["sent_monotonic_ns"]
            if last is not None:
                delays.append((sent-last)*1e-9)
            active += s["duration_s"]
            if s["samples"]:
                last = s["samples"][-1][0]
                if s["accepted"]:
                    waits.append((last-sent)*1e-9-s["duration_s"])
        if "measured_fk" in s:
            z = np.array(s["measured_fk"])
            s["execution_m_rad"] = pose_error(row,z)
            s["rotation"] = channel_angle(x, np.array(s["goal"]), z)
            s["path_fk_mm"] = [(tr.fk(np.array(v[1:]))[:3,3]*1000).tolist() for v in s["samples"]]
    stroke.update(commanded_seconds=active,settle_extra_s=waits,between_s=delays,
                  physical_tcp="UNMEASURED")
    if stroke["steps"] and last is not None:
        start = next(s["sent_monotonic_ns"] for s in stroke["steps"] if "sent_monotonic_ns" in s)
        stroke["elapsed_motion_s"] = (last-start)*1e-9


def export_run(folder, tr):
    events = [json.loads(x) for x in (folder/"events.jsonl").read_text().splitlines()]
    run = read_run(folder,tr)
    run["attempt"] = folder.name
    run["feedback"] = [e["raw"] for e in events if e["event"]=="matched_feedback"]
    run["audit"] = [e for e in events if e["event"] in
                    ("case_begin","case_end","failure","start_recheck","echo","forwarded",
                     "dispatch_intent","published","stop_requested","stroke_end")]
    run["sent"] = sum(e["event"]=="published" for e in events)
    run["outcome"] = ("COMPLETE" if run["completed"] else
                      "STOPPED_HARDWARE_FAULT" if run["sent"] else "PRE_DISPATCH_REJECTED")
    for s in run["strokes"]:
        annotate(tr,s)
        s["status"] = ("PHYSICAL_EXECUTION_COMPLETE" if s["PHYSICAL_EXECUTION_COMPLETE"]
                       else "STOPPED_HARDWARE_FAULT" if any("sent_monotonic_ns" in row
                       for row in s["steps"]) else "NOT_RUN")
        s["uid"] = folder.parent.name+"/"+folder.name+"/"+s["stage"]
        s["sha256"] = digest(s)
    return run


def preflight(path):
    src = load(path)
    out = {k:src.get(k) for k in ("stationary","owner","error","unchanged")}
    out.update(file=path.name,digest=digest(src),windows=[])
    for w in src["windows"]:
        a = np.array(w["rows"])
        b = np.median(a[:11,3:],axis=0)
        out["windows"].append(dict(samples=len(a), counts=w["counts"], elapsed=w["elapsed"],
            baseline=b.tolist(), first=a[0].tolist(), last=a[-1].tolist(),
            span_ms_p50_p95_max=np.percentile((a[:,2]-a[:,1])/1e6,[50,95,100]).tolist(),
            max_gap_ms=np.diff(a[:,2]).max()/1e6, sequential=bool((np.diff(a[:,0])==1).all()),
            isolated_rows=a[(abs(a[:,3:]-b)>3).any(axis=1)].tolist()))
    return out

def publish(data, dest):
    tr = rig()
    offline, vla = [load(data/"screen"/n) for n in ("offline.json","vla.json")]
    entries = offline.pop("entries")
    runs = [export_run(folder,tr) for folder in sorted(data.glob("live*"))
            if (folder/"events.jsonl").is_file()]
    dest.mkdir(parents=True,exist_ok=True)
    save(dest,"preflight.json",[preflight(f) if f.stat().st_size else
         dict(file=f.name,error="empty or interrupted preflight") for f in sorted(data.glob("health*.json"))])
    save(dest,"runs.json",runs)
    if (data/"post.json").exists():
        save(dest,"post.json",{p.name:load(p) for p in sorted(data.glob("post*.json"))})
    if (data/"tail.json").exists():
        tail = load(data/"tail.json")
        samples = np.array(tail.pop("positions"))
        if len(samples):
            p = samples[:,3:]
            tail.update(count=len(p), sequential=bool(np.all(np.diff(samples[:,0])==1)),
                        first=samples[0].tolist(), last=samples[-1].tolist(),
                        min=p.min(0).tolist(), max=p.max(0).tolist(), median=np.median(p,0).tolist(),
                        last_xyz_mm=(tr.fk(p[-1])[:3,3]*1000).tolist())
            if len(p)>1:
                tail["max_gap_ms"] = float(np.max(np.diff(samples[:,2]))/1e6)
        save(dest,"post_stop.json",tail)
    trials = {}
    for run in runs:
        for s in run["strokes"]:
            if not s["stage"].startswith("return/") and any("sent_monotonic_ns" in a for a in s["steps"]):
                trials[s["stage"]] = s
    summary = {}
    for k,c in entries.items():
        live = trials.get(k,{})
        fields = {key:live.get(key,False) for key in (
            "PHYSICAL_EXECUTION_COMPLETE","JOINT_TRACKING_PASS","NOMINAL_TASKSPACE_PASS")}
        fields.update(uid=data.name+"/"+k,definition_hash=digest(c["spec"]),OFFLINE_IK_PASS=c["OFFLINE_IK_PASS"],QUANTIZED_PATH_PASS=c["QUANTIZED_PATH_PASS"],
                      PHYSICAL_TCP_UNMEASURED=True, attempted=bool(live), accepted_steps=live.get("accepted_steps",0))
        fields["state"] = ("PHYSICAL_EXECUTION_COMPLETE" if fields["PHYSICAL_EXECUTION_COMPLETE"] else
            "STOPPED_HARDWARE_FAULT" if live else "NOT_RUN" if c["status"]=="REVIEWABLE" else "SKIPPED_INFEASIBLE")
        summary[k]=fields
    counts = Counter(f["state"] for f in summary.values())
    save(dest,"summary.json",dict(initial=offline, cases=summary, counts=dict(counts),
         recoveries={s["stage"]:s["status"] for r in runs for s in r["strokes"]
                     if s["stage"].startswith("return/")},
         runs=[dict(outcome=r["outcome"],attempt=r["attempt"],commands=r["sent"],error=r.get("error")) for r in runs],
         native_prefix=[c["prefix"] for c in vla["cases"]], resampled=0))
    folders = {"step_size":"PS","directions":"A","rotations":"C","coupled":"D"}
    for d,keys in folders.items():
        (dest/d).mkdir(exist_ok=True)
        save(dest/d,"candidates.json",{k:v for k,v in entries.items() if k[0] in keys})
    (dest/"vla_replay").mkdir(exist_ok=True)
    save(dest/"vla_replay","native.json",vla)
    plans = []
    for f in sorted(data.glob("dry*/plan.json")):
        plan = load(f)
        identity = plan["identity"].copy()
        identity.pop("boot")
        plans.append(dict(folder=f.parent.name, identity=identity, request=plan["request"],
             initial=plan["initial"],hash=digest(plan),
             paths={k:[v["pulse"] for v in rows] for k,rows in plan["paths"].items()}))
    save(dest,"manifest.json",dict(export_sources={p.name:sha256(p.read_bytes()).hexdigest()
         for p in Path(__file__).parent.glob("*phase15_suite.py")},raw_sha256={str(f.relative_to(data)):sha256(f.read_bytes()).hexdigest()
         for pattern in ("live*/events.jsonl","dry*/plan.json","dry*/candidates.json","health*.json",
                         "limits.json","suite.json","tests.log","tail.json") for f in sorted(data.glob(pattern))},
         experiment=data.name, config=load(data/"suite.json"),
         plans=plans, hashes={str(f.relative_to(dest)):sha256(f.read_bytes()).hexdigest()
               for f in sorted(dest.rglob("*")) if f.is_file() and f.name!="manifest.json"}))
    print(counts)
    return entries, trials, vla


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path)
    parser.add_argument("dest", type=Path)
    args = parser.parse_args()
    publish(args.data,args.dest)
