"""D1 host-receive diagnostics and offline loop. Only emit aggregates."""
from pathlib import Path
import json
import os
import numpy as np
from deployment.local.phase18e import encode_state, compare_seeds
from deployment.local.phase19 import cycle
from deployment.local.phase20 import goals, plan
from deployment.local.tests.phase20_fixture import reference_rig
from deployment.local.tests.phase20_replay import records


if __name__=="__main__":
    root = Path(os.environ["HISTDIR"])
    tr = reference_rig(os.environ["MODEL"],os.environ["VENDOR"])
    meta = json.loads((root/"d1/meta.json").read_text())
    responses = compare_seeds(json.loads((root/"phase18/response.json").read_text()))
    assert all(s["same_tokens"] and s["decoded"]["chunk"]==0
               for seed in responses.values() for s in seed.values())
    print("seeds",len(responses))
    for m in meta:
        s = encode_state(m,tr,mode="diagnostic",max_skew=.1)
        np.testing.assert_allclose(s["task_state"]["nominal_T"],m["nominal_fk"],atol=1e-10)
        print(round(s["receive_span_s"]*1000,3))
    rows = [x for x in records() if x["seed"]==7 and x["key"]=="A1"]
    lookup = {x["id"]:x["a"] for x in rows}
    observations = sorted([m for m in meta if m["observation_id"] in lookup],
                          key=lambda m:m["feedback_timestamp"][-1][1])
    assert len(observations)==3
    def recorded(o,state):
        oid = o["observation_id"]
        return dict(request_id=oid,values=lookup[oid])
    def screen(s,actions):
        p = s["robot_state"]["pulse"][:5]
        return plan(tr,p,goals(tr.fk(p),actions))
    for k in (1,3,5,10):
        trace = cycle(observations,lambda m:encode_state(m,tr,max_skew=.1),
                      recorded,screen,mode="replay",k=k)
        print("K",k,"prefixes",[len(t["selected"]) for t in trace])
