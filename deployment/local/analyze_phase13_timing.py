"""Observed timing from completed batches. Offline IK is a separate benchmark."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import time
import numpy as np
from deployment.local.analyze_phase12_drift import rig
from deployment.local.phase1_supervised import require


def analyze(raw, stage, tr):
    ev=[json.loads(line) for line in raw.splitlines()]
    require(ev[-1]["event"]=="complete","incomplete trace")
    starts=[idx for idx,e in enumerate(ev) if e["event"]=="validated"]
    reads={e["sample"]["host_response_end_monotonic_ns"]:e["sample"]
           for e in ev if e["event"]=="read"}
    result=[]
    last=None
    for a,b in zip(starts,starts[1:]+[len(ev)]):
        v=ev[a]
        if v["stage"]!=stage:
            continue
        row=v["plan"]
        pub,=[e for e in ev[a:b] if e["event"]=="published"]
        t=pub["before_ns"]
        anchor=reads[v["feedback_end_ns"]]
        start=np.array(row["start"][:5])
        delta=np.array(row["pulse"])-start
        axis=np.argmax(abs(delta))
        track=[e for e in ev[a:b] if e["event"]=="tracking"]
        ends=np.array([e["received_ns"] for e in track])
        x=np.array([e["pulse"][:5] for e in track])
        mt=(ends-t)/1e6
        moved=np.flatnonzero((x[:,axis]-start[axis])*np.sign(delta[axis])>=2)
        last_out=np.flatnonzero(abs(x[:,axis]-x[-1,axis])>2)
        arrival=mt[last_out[-1]+1] if len(last_out) else mt[0]
        first=mt[moved[0]] if len(moved) else None
        spans=[reads[k]["host_transaction_span_ns"]/1e6 for k in ends]
        command_ms=row["duration_s"]*1000
        offline=[]
        for _ in range(3):
            tick=time.perf_counter_ns()
            sol=tr.ik.solve(np.array(row["goal"]),np.array(row["q0_rad"]))
            offline.append((time.perf_counter_ns()-tick)/1e6)
            require(sol.accepted,"offline IK rejected")
        result.append(dict(step=v["index"]+1,command_ms=command_ms,
            publish_call_ms=(pub["sent_ns"]-t)/1e6,window_ms=mt[-1],
            after_duration_ms=mt[-1]-command_ms,first_response_ms=first,
            enters_final_band_ms=arrival,observed_motion_ms=max(0,arrival-first) if first is not None else None,
            after_band_ms=mt[-1]-arrival,
            pre_read_ms=anchor["host_transaction_span_ns"]/1e6,
            anchor_to_validation_ms=(v["mono_ns"]-v["feedback_end_ns"])/1e6,
            validation_to_publish_ms=(t-v["mono_ns"])/1e6,
            tracking_read_sum_ms=sum(spans),tracking_read_count=len(spans),
            tracking_read_max_ms=max(spans),offline_ik_median_ms=float(np.median(offline)),
            gap_ms=(t-last)/1e6 if last is not None else 0,
            gap_before_read_ms=(anchor["host_request_start_monotonic_ns"]-last)/1e6 if last is not None else None))
        last=int(ends[-1])
    require(result,"stage absent")
    totals={k:sum(s[k] for s in result if s[k] is not None)
            for k in ("command_ms","window_ms","after_duration_ms","gap_ms","tracking_read_sum_ms",
                      "observed_motion_ms","tracking_read_count","offline_ik_median_ms")}
    totals["total_ms"]=totals["window_ms"]+totals["gap_ms"]
    totals["tracking_read_mean_ms"]=totals["tracking_read_sum_ms"]/totals["tracking_read_count"]
    totals["between_read_ms"]=sum(s["pre_read_ms"] for s in result[1:])
    totals["between_validate_ms"]=sum(s["anchor_to_validation_ms"] for s in result[1:])
    return dict(input_sha=sha256(raw).hexdigest(),git=ev[0]["git"],stage=stage,totals=totals,steps=result)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("events",type=Path)
    parser.add_argument("stage")
    parser.add_argument("output",type=Path)
    args=parser.parse_args()
    record=analyze(args.events.read_bytes(),args.stage,rig())
    print(record["totals"])
    args.output.write_text(json.dumps(record,allow_nan=False,indent=2)+"\n")


if __name__=="__main__":
    main()
