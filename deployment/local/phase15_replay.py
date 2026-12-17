"""Unmodified archived actions against a single, fixed initial FK. No ROS."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from deployment.local.analyze_phase12_drift import rig
from deployment.local.phase12_tracking import sample40
from deployment.local.phase14_taskspace import margins
from deployment.local.phase1_supervised import require
from workspace_analysis.retargeting.source_action import interpret_chunk, source_goal


def replay(tr, start, action):
    # Integrate from the original reference, never from a quantized candidate.
    ref = tr.fk(start)
    p = start.copy()
    rows = []
    reason = None
    for delta in interpret_chunk(action).deltas:
        ref = source_goal(ref,delta,previous_goal_orientation=ref[:3,:3])
        try:
            row = tr.solve(p,ref)
        except ValueError as exc:
            reason = str(exc)
            break
        p[:5] = row["pulse"]
        rows.append(dict(pulse=row["pulse"],error=row["rounded_error"],
                         margin=margins(tr,p)["pulse_minus_plus"]))
    return dict(seq=action["observation_seq"],prefix=len(rows),error=reason,rows=rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("history",type=Path)
    parser.add_argument("out",type=Path)
    args = parser.parse_args()
    sample40(args.history)  # existing SHA-256 verification
    data = (args.history/"inference_responses.jsonl").read_bytes()
    initial = json.loads((args.out/"diagnostics.json").read_text())["p"]
    model = rig()
    cases = []
    for i,line in enumerate(data.splitlines()):
        a = {k:v for k,v in json.loads(line).items() if k not in ("round_trip_s","encoding_s")}
        require(a["observation_seq"]==i, "sequence mismatch")
        cases.append(replay(model,np.array(initial),a))
    require(len(cases)==41,"incomplete archive")
    result = dict(source="REAL_VLA_ACTION",mapping="base identity, nominal TCP",
                  physical="NOT_RUN",sha256=sha256(data).hexdigest(),initial=initial,cases=cases)
    (args.out/"fixed_vla.json").write_text(json.dumps(result,allow_nan=False)+"\n")
    print([c["seq"] for c in cases if c["prefix"]==10])


if __name__=="__main__":
    main()
