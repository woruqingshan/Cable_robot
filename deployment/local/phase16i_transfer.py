"""Fixed, separately reviewed staging waypoints. No publishing or automatic return."""
import json
import time
from urllib.request import urlopen
import numpy as np
from deployment.local.phase1_adapter import NAMES, URDF
from deployment.local.phase1_trajectory import review_path
from deployment.local.phase1_supervised import require


def specs(req):
    rows = req["strokes"]
    require(req["continuous"] is True and req["rate"] == 22 and
            list(rows) == req["suite"] == ["T1","T2a","T3a","T4"], "transfer order")
    for v in rows.values():
        require(len(v)==6 and all(type(x) is int for x in v) and v[-1]==3, "waypoint")
    return rows


def waypoint(tr, p, stroke, region):
    target = np.array(stroke[:5])
    delta = target-p[:5]
    require(0 < delta[2] <= 60 and -32 <= delta[1] < 0 and
            max(abs(delta[[0,4]])) <= 4 and abs(delta[3]) <= 9, "transfer increments")
    review_path(tr,p,target,region)
    q = tr.q(target)
    encoded = tr.a.encode([q], names=NAMES, units="absolute_rad", model_sha=URDF,
                          local=np.array(region["arm_pulse"]))[0]
    require(np.array_equal(encoded,target), "waypoint roundtrip")
    f = tr.fk(target).tolist()
    return dict(start=p.tolist(), pulse=target.tolist(), target_rad=q.tolist(),
                urdf=URDF, goal=f, rounded_fk=f, duration_s=stroke[5])


def preview(tr,start,req):
    paths = {}
    p = start.copy()
    for name,stroke in specs(req).items():
        row = waypoint(tr,p,stroke,req["region"])
        paths[name] = [row]
        p[:5] = row["pulse"]
    return paths, dict(source="SUPERVISED_STAGING")


def recording():
    # Staging requires live, recorded RGB and feedback. No board scale or Tag claim.
    with urlopen("http://127.0.0.1:8767/status.json",timeout=.15) as reply:
        s = json.load(reply)
    now = time.monotonic_ns()
    f = s["frame"]
    require(s["commands"] is None and 0 <= now-f["t"] < 300_000_000
            and 0 <= now-s["pulse"][2] < 300_000_000
            and now-s["begin"] < (s["seconds"]-15)*1e9
            and abs(f["stamp"]-f["depth_stamp"])<=50_000_000, "stale staging view")
    return dict(layout="staging", t=f["t"], stamp=f["stamp"])
