"""Summarize a completed reviewed batch from local event logs, without ROS."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import numpy as np
from deployment.local.phase1_supervised import digest, require
from deployment.local.phase1_trajectory import distances
from deployment.local.analyze_phase12_drift import rig


def analyze(plan, raw):
    tr = rig()
    events = [json.loads(line) for line in raw.splitlines()]
    require(events[-1]["event"]=="complete", "incomplete run")
    require(next(e["plan_sha"] for e in events if e["event"]=="approved")==digest(plan),
            "wrong plan")
    require(all(events[0][k]==v for k,v in plan["identity"].items()), "identity mismatch")
    starts = [i for i,e in enumerate(events) if e["event"]=="validated"]
    reads = {r["sample"]["host_response_end_monotonic_ns"]:r["sample"]
             for r in events if r["event"]=="read"}
    require(all(r["valid"] and r["source_type"]=="vendor_sdk_get_state_service"
                and 0<r["host_transaction_span_ns"]<=500_000_000 for r in reads.values()),
            "invalid read")
    templates, = plan["paths"].values()
    require(len(templates)==len(starts)==events[-1]["commands"],"unexpected command count")
    t0 = next(e["before_ns"] for e in events if e["event"]=="published")
    trace, steps, speeds, windows = [], [], [], []
    for idx,(a,b) in enumerate(zip(starts,starts[1:]+[len(events)])):
        group=events[a:b]
        def one(key):
            event, = [e for e in group if e["event"]==key]
            return event
        start=one("validated")
        r=start["plan"]
        p=np.array(r["start"])
        target=np.array(r["pulse"])
        before=one("published")["before_ns"]
        cmd=one("dispatch_intent")["command"]
        end=one("accepted_segment")
        require(cmd=={str(i+1):v for i,v in enumerate(r["pulse"]) if p[i]!=v},"bad command")
        for key in ("echo","forwarded"):
            require({str(i):v for i,v in one(key)["positions"]}==cmd,"bad echo")
        initial=reads[start["feedback_end_ns"]]
        require([initial["pulses"][str(j)] for j in (1,2,3,4,5,10)]==p.tolist(),"bad anchor")
        template=templates[idx]
        if "witness_rad" in template:
            goal=tr.ik.tcp(np.array(template["witness_rad"]))
            require(tr.solve(p,goal)["pulse"]==r["pulse"],"IK replay mismatch")
        if "trial" in template:
            require(list(cmd)==["3"] and cmd["3"]==template["pulse"][2],"unexpected channel")
        rows=[e for e in group if e["event"]=="tracking"]
        require(rows[-1]["pulse"]==end["actual"],"inconsistent terminal sample")
        times=np.array([before]+[e["received_ns"] for e in rows],dtype=np.int64)
        points=np.array([p.tolist()]+[e["pulse"] for e in rows])[:,:5]
        delta=target-p[:5]
        axis=int(np.argmax(abs(delta)))
        progress=(points[:,axis]-p[axis])*np.sign(delta[axis])
        valid=np.flatnonzero(progress>=2)
        velocity=np.diff(points,axis=0)/(np.diff(times)[:,None]*1e-9)
        speeds.extend(abs(velocity).tolist())
        # Whole feedback frames only. Avoid a tiny first interval at the command edge.
        for i in range(1,len(times)):
            k=np.searchsorted(times,times[i]+300_000_000)
            if k<len(times):
                windows.append(abs(points[k]-points[i])/((times[k]-times[i])*1e-9))
        for e in rows:
            trace.append(dict(step=idx+1,t_s=(e["received_ns"]-t0)*1e-9,pulse=e["pulse"],
                              rad=e["rad"],error_rad=e["error_rad"],
                              tcp_mm=(tr.fk(e["pulse"])[:3,3]*1000).tolist()))
        elapsed=(times[-1]-before)*1e-9
        steps.append(dict(step=idx+1,label=r.get("trial"),witness_rad=template.get("witness_rad"),
            start=p.tolist(),start_rad=r["q0_rad"],start_fk=r["fk0"],goal=r["goal"],
            target_rad=r["target_rad"],pulse=r["pulse"],command=cmd,actual=end["actual"],
            actual_rad=end["measured_rad"],fk=end["measured_fk"],error_m_rad=end["measured_error_m_rad"],
            error_pulse=rows[-1]["target_minus_actual"],state=end["state"],task=end["task_space_accepted"],
            joint=end["joint_reached"],publish_s=(before-t0)*1e-9,planned_s=r["duration_s"],
            actual_s=float(elapsed),axis=axis+1,
            latency_ms=float((times[valid[0]]-before)*1e-6) if len(valid) else None,
            peak_pulse_s=np.max(abs(velocity),axis=0).tolist(),
            mean_abs_net_pulse_s=(abs(points[-1]-points[0])/elapsed).tolist(),
            overshoot_pulse=int(max(0,progress.max()-abs(delta[axis]))),
            max_backtrack_pulse=int(max(np.maximum.accumulate(progress)-progress)),
            final_window_span=np.ptp(points[-3:],axis=0).tolist()))
    xyz=np.array([steps[0]["start_fk"]]+[s["fk"] for s in steps])[:,:3,3]
    elapsed=trace[-1]["t_s"]
    planned=sum(s["planned_s"] for s in steps)
    dwell=sum(s["actual_s"] for s in steps)-planned
    q=np.array([steps[0]["start"]]+[s["actual"] for s in steps])[:,:5]
    return dict(source=events[0]["source"],git=events[0]["git"],urdf=events[0]["urdf"],
        driver=events[0]["owner"][4],plan_sha=digest(plan),events_sha=sha256(raw).hexdigest(),
        request=plan["request"],points=len(steps),reads=len(reads),frames=len(trace),
        task=sum(s["task"] for s in steps),joint=sum(s["joint"] for s in steps),
        elapsed_s=elapsed,planned_s=planned,peak_300ms_pulse_s=np.max(windows,axis=0).tolist() if windows else None,settle_overhead_s=dwell,
        between_s=elapsed-planned-dwell,peak_pulse_s=np.max(speeds,axis=0).tolist(),
        mean_waypoint_pulse_s=(abs(np.diff(q,axis=0)).sum(0)/elapsed).tolist(),
        max_excursion_m=float(np.linalg.norm(np.array([s["tcp_mm"] for s in trace])*.001-xyz[0],axis=1).max()),
        **distances(xyz)),steps,trace


def main():
    ap=argparse.ArgumentParser()
    for key in ("plan","events","out"):
        ap.add_argument("--"+key,type=Path,required=True)
    args=ap.parse_args()
    stats,steps,trace=analyze(json.loads(args.plan.read_text()),args.events.read_bytes())
    args.out.mkdir(parents=True,exist_ok=True)
    for name,data in [("summary",stats),("steps",steps)]:
        (args.out/(name+".json")).write_text(json.dumps(data,indent=2,allow_nan=False)+"\n")
    with (args.out/"feedback.jsonl").open("w") as f:
        for r in trace:
            print(json.dumps(r,allow_nan=False,separators=(",",":")),file=f)
    print({k:v for k,v in stats.items() if k not in ("driver","source","request")})
    for s in steps:
        print(s["step"],s["label"],s["error_pulse"],s["latency_ms"],s["overshoot_pulse"],s["max_backtrack_pulse"])


if __name__=="__main__":
    main()
