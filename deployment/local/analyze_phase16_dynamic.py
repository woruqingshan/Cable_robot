"""Compare synchronized host windows. Housing and TCP are different points."""
import argparse
import json
from pathlib import Path

import numpy as np

from deployment.local.analyze_phase12_drift import rig
from deployment.local.phase1_trajectory import pose_error


def compare(tr, vision, log):
    frames = [r for r in vision if r["kind"]=="frame"]
    pulses = [r["row"] for r in vision if r["kind"]=="pulse"]
    def endpoint(lo, hi):
        subset = [r for r in frames if lo<=r["t"]<=hi and (r.get("point") or {}).get("xyz")]
        actual = [r[3:] for r in pulses if lo<=r[2]<=hi]
        if len(subset)<4 or len(actual)<3:
            return None
        xyz = np.array([r["point"]["xyz"] for r in subset])
        p = np.rint(np.median(actual,0)).astype(int).tolist()
        return dict(housing_camera_mm=np.median(xyz,0).tolist(),
                    scatter_mm=np.ptp(xyz,0).tolist(),frames=len(subset),
                    min_inliers=min(r["point"]["inliers"] for r in subset),
                    pulses=actual,median_pulse=p,base_fk_mm=(tr.fk(p)[:3,3]*1000).tolist())
    results=[]
    for i,r in enumerate(log):
        if r["event"]!="published":
            continue
        plan = next(x for x in reversed(log[:i]) if x["event"]=="validated")
        row = plan["plan"]
        segment=[]
        for v in log[i+1:]:
            if v["event"] in ("published","validated","replanned"):
                break
            segment.append(v)
        accepted=next((x for x in segment if x["event"]=="accepted_segment"),None)
        start=r["sent_ns"]
        record=dict(stage=plan["stage"],sent_ns=start,command=row["pulse"],
                    approved_start=row["start"],ik_error_m_rad=row["ik_error"],
                    rounded_error_m_rad=row["rounded_error"],
                    accepted=accepted,physical_tcp="UNMEASURED")
        results.append(record)
        if not accepted:
            record["failure"]=[x for x in segment if x["event"] in ("failure","stop_requested","settled")]
            continue
        end=accepted["mono_ns"]
        if plan["stage"] == "G_pilot":
            from deployment.local.phase16g_measure import measurement
            try:
                if sum(x["event"] == "published" for x in log) != 1:
                    raise ValueError("expected one pilot publication")
                record.update(measurement(tr, vision, start, end, row))
            except ValueError as exc:
                record["measurement_failure"] = str(exc)
            continue
        a=endpoint(start-550_000_000,start-20_000_000)
        b=endpoint(end-200_000_000,end+300_000_000)
        record.update(before=a,after=b)
        if not a or not b:
            continue
        delta=np.subtract(b["housing_camera_mm"],a["housing_camera_mm"])
        fk=np.subtract(b["base_fk_mm"],a["base_fk_mm"])
        nominal=tr.fk(b["median_pulse"])
        record.update(visual_delta_camera_mm=delta.tolist(),fk_delta_base_mm=fk.tolist(),
                      housing_distance_mm=float(np.linalg.norm(delta)),
                      nominal_tcp_distance_mm=float(np.linalg.norm(fk)),
                      distance_difference_mm=float(np.linalg.norm(delta)-np.linalg.norm(fk)),
                      target_minus_actual=np.subtract(row["pulse"],b["median_pulse"][:5]).tolist(),
                      median_error_m_rad=pose_error(np.array(row["goal"]),nominal))
    return results


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("vision",type=Path)
    parser.add_argument("motion",type=Path)
    parser.add_argument("out",type=Path)
    args=parser.parse_args()
    def load(path):
        return [json.loads(line) for line in path.read_text().splitlines(keepends=True)
                if line.endswith("\n")]
    result=compare(rig(),load(args.vision),load(args.motion))
    args.out.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
