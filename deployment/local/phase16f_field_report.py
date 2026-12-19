"""Offline report on a completed shadow recording. No ROS client."""
from pathlib import Path
import json
import sys
import numpy as np

from deployment.local.phase16f_events import history,save,table
from deployment.local.phase16f_replay import compare,plot


def geometry(p):
    from deployment.local.analyze_phase12_drift import rig
    from deployment.local.phase14_taskspace import margins,request,plan_case
    tr=rig()
    ref=np.median(p[:11],axis=0).astype(int)
    def relative(x):
        unique,indices=np.unique(x[:,:5],axis=0,return_inverse=True)
        distance=np.array([np.linalg.norm(tr.fk(q)[:3,3]-tr.fk(ref)[:3,3])*1000
                           for q in unique])[indices.ravel()]
        return [float(np.percentile(distance,95)),float(max(distance))]
    est=np.median(np.lib.stride_tricks.sliding_window_view(p,5,axis=0),axis=2).astype(int)
    start=est[-1]
    spec=dict(request("A",(0,0,1),8),steps=1,total_s=6,sampling="resolve")
    case=plan_case(tr,start,spec)
    record=dict(review="NOT_AUTHORIZED",collision="NOT_VALIDATED",end_median=start.tolist(),
                start_margins=margins(tr,start),spec=spec,offline=case["OFFLINE_IK_PASS"],
                raw_fk_p95_max_mm=relative(p[4:]),median_fk_p95_max_mm=relative(est),
                initial_xyz_mm=(1000*tr.fk(start)[:3,3]).tolist())
    if case["OFFLINE_IK_PASS"]:
        row=case["rows"][0]
        record.update(delta_pulse=np.subtract(row["pulse"],start[:5]).tolist(),
                      endpoint_margins=row["margins"],sampled_xyz_mm=case["xyz_mm"],
                      peak_error_m_rad=row["max_sample_error_m_rad"],
                      rounded_error_m_rad=row["rounded_error"])
    else:
        record["rejection"]=str(case["rejection"])[:120]
    return record


def analyze(file,out):
    data=[json.loads(l) for l in file.read_text().splitlines()]
    if data[-1]["kind"]!="complete":
        raise ValueError("Incomplete live observation")
    r,m=history(file)
    f=np.array(m["frames"])
    m["live"]=[v["output"] for v in data if v["kind"]=="shadow"]
    stats,ev,trace=compare("Field",r,m,f,out)
    latency=np.array([v["t"]-v["output"]["row"][2] for v in data if v["kind"]=="shadow"])/1e6
    status=[v["data"] for v in data if v["kind"]=="status"]
    audit=data[next(i for i,v in enumerate(data) if v["kind"]=="audit")]
    stats.update(verified_replay=True,duration_s=(r[-1,2]-r[0,2])/1e9,
                 optical_n=len(f),optical_gap_ms=float(max(np.diff(f[:,0]))/1e6) if len(f)>1 else None,
                 driver_begin=status[0]["collector"],driver_end=status[-1]["collector"],
                 callback_ms=np.percentile(latency,[50,95,100]).tolist(),
                 interval_ms=np.percentile(np.diff(r[:,2])/1e6,[50,95,100]).tolist(),
                 provenance=dict(git=audit["identity"]["git"],source=audit["source"],
                    servo=audit["identity"]["source"],rrc=audit["identity"]["rrc"][-1],
                    pubs=audit["pubs"],optical=[audit["optical"],data[-1]["optical"]]))
    out.mkdir(exist_ok=True)
    save(out/"result.json",stats)
    table(out/"events.csv",ev)
    plot("Field",r,trace,ev,out/"Field.png")
    save(out/"proposal.json",geometry(r[:,3:]))
    print(stats["groups"],stats["combined_stationary"],stats["states"])


if __name__=="__main__":
    analyze(Path(sys.argv[1]),Path(sys.argv[2]))
