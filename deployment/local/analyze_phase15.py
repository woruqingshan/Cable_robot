"""Reproduce the no-command diagnostics and matched-time comparisons."""
import argparse
from hashlib import sha256
import itertools
import json
from pathlib import Path

import numpy as np

from deployment.local.phase1_adapter import ArmMap
from deployment.local.phase1_supervised import require, CONFIG_FILE
from deployment.local.phase1_trajectory import Trajectory
from deployment.local.phase14_taskspace import request, margins, plan_case
from workspace_analysis.robot.model import load_model
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK


def visual(data):
    frames = np.array([x for x in data['frames'] if len(x)==6])
    samples = [x for x in data['samples'] if x[3] is not None]
    times = frames[:,0]
    events = []
    baseline = []
    for a,b in zip(samples,samples[1:]):
        if b[1]!=a[1]+1:
            continue
        mask = (times>=a[2]-50e6)&(times<=b[2]+100e6)
        if not mask.any():
            continue
        peak = float(max(frames[mask,5]))
        delta = np.subtract(b[3],a[3])
        if max(abs(delta))>3:
            events.append(dict(sequence=b[1],delta=delta.tolist(),peak_px=peak))
        else:
            baseline.append(peak)
    return dict(frames=len(data['frames']),tracked=len(frames),samples=len(samples),
                features_median=float(np.median(frames[:,2])),events=events,
                event_p50_max=np.percentile([e["peak_px"] for e in events],[50,100]).tolist() if events else [],
                other_p50_p95_max=np.percentile(baseline,[50,95,100]).tolist())


def trials():
    for d in itertools.product((0,1,-1),repeat=3):
        if not any(d):
            continue
        name = "".join(("+" if v>0 else "-")+k for v,k in zip(d,"XYZ") if v)
        for mode in ("position_only","full_pose"):
            yield "A/"+mode+"/"+name,request("A",d,20,mode=mode)
    for name,axis in zip(("X","Y","Z","toolZ"),((1,0,0),(0,1,0),(0,0,1),(0,0,1))):
        for angle in (-10,-5,5,10):
            yield f"C/{name}/{angle}",request("C",axis=axis,deg=angle,
                                              frame="tool" if name=="toolZ" else "base_link")
    for angle in (-10,0,5,10):
        yield f"D/{angle}",request("D",(0,1,0),20,deg=angle)


def compare(tr,p):
    for name,spec in trials():
        for mode in ("resolve","shared20"):
            for n in (10,4,2):
                test = dict(spec,sampling=mode,steps=n,total_s=8)
                c = plan_case(tr,p,test)
                row = dict(name=name,sampling=mode,n=n,pass_ik=c["OFFLINE_IK_PASS"],
                           reference_prefix=c["reference_prefix"],sampled_prefix=c["prefix"])
                if c["OFFLINE_IK_PASS"]:
                    path = [s["pulse"] for s in c["rows"]]
                    changes = np.abs(np.diff([p[:5].tolist()]+path,axis=0)).max(axis=1)
                    row.update(pulses=path,swing=[int(min(changes)),int(max(changes))],
                               final=c["commanded"],xyz_mm=c["xyz_mm"],
                               peak_error=np.max([v["max_sample_error_m_rad"]
                                                  for v in c["rows"]],axis=0).tolist())
                else:
                    row.update(reason=c["rejection"]["error"],failure_index1=c["rejection"]["step"])
                yield row


def matched_window(folder):
    d = json.loads((folder/"enhanced.json").read_text())
    raw = json.loads((folder/"enhanced_raw.json").read_text())
    rows = d.pop("rows")
    events = []
    for prev,curr in zip(rows,rows[1:]):
        for i,(a,b) in enumerate(zip(prev[3:],curr[3:])):
            if abs(a-b)>3:
                frames = [raw[str(k[0])]["channels"][i] for k in (prev,curr)]
                events.append(dict(servo_id=(1,2,3,4,5,10)[i],seq=curr[0],values=[a,b],
                                   payloads=[f["raw_payload_hex"] for f in frames],
                                   verified=all(f["outer_frame_validated"] for f in frames)))
    d.update(events=events,raw_sha256=sha256((folder/"enhanced_raw.json").read_bytes()).hexdigest())
    return d


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data",type=Path)
    parser.add_argument("out",type=Path)
    args = parser.parse_args()
    r = args.data
    h = json.loads((r/"observer.json").read_text())
    require(h["unchanged"] and not h["error"], "observer did not complete")
    windows = []
    for w in h["windows"]:
        a = np.array(w["rows"])
        jumps = abs(np.diff(a[:,3:],axis=0))
        windows.append(dict(counts=w["counts"],elapsed=w["elapsed"],n=len(a),
                            max_jump=jumps.max(0).tolist(),jumps_gt3=(jumps>3).sum(0).tolist(),
                            first=a[0].tolist(),last=a[-1].tolist()))
    p = a[-1,3:]
    model = load_model("workspace_analysis/config/workspace.yaml")
    limits = json.loads((r/"limits.json").read_text())
    tr = Trajectory(ArmMap(model,CONFIG_FILE,limits),ReferencePoseIK(model),22)
    stats = dict(windows=[matched_window(r/f"w{i}") for i in (1,2)],
                 stream=windows,owner=h["owner"],visual=visual(json.loads((r/"wrist.json").read_text())),
                 p=p.tolist(),margins=margins(tr,p),device_limits=limits,rate=tr.rate,
                 source="SYNTHETIC_TASKSPACE_TEST",execution="NOT_RUN")
    args.out.mkdir(parents=True,exist_ok=True)
    (args.out/"diagnostics.json").write_text(json.dumps(stats,indent=2,allow_nan=False)+"\n")
    with (args.out/"comparison.jsonl").open("w") as f:
        for row in compare(tr,p):
            print(json.dumps(row,allow_nan=False),file=f,flush=True)


if __name__=="__main__":
    main()
