"""Relative or explicitly fixed one-axis strokes; only phase1_batch may send them."""
import numpy as np
from deployment.local.phase1_adapter import NAMES, URDF
from deployment.local.phase1_supervised import require
from deployment.local.phase1_trajectory import review_path
from deployment.local.phase14_taskspace import margins


def specs(req):
    names = req["suite"]
    require(req["continuous"] is True and req["rate"] == 22 and
            type(names) is list and names and len(set(names)) == len(names)
            and list(req["strokes"]) == names, "joint schedule")
    for label, stroke in req["strokes"].items():
        require(label.isalnum() and label.startswith("J") and type(stroke) is list
                and (len(stroke) == 3 or (req.get("kind")=="tag_joint" and
                     len(stroke)==4 and stroke[3]=="absolute"))
                and all(type(x) is int for x in stroke[:3]), "invalid stroke")
        j, delta, seconds = stroke[:3]
        if len(stroke)==4:
            require(j in (1,3) and 2<=seconds<=5 and 0<=delta<=1000,"absolute specification")
            continue
        require(1 <= j <= 5 and 0 < abs(delta) <= 50 and 2 <= seconds <= 12
                and abs(delta) <= seconds*req["rate"], "invalid joint, distance or duration")
    return req["strokes"]


def relative(tr, p, stroke, region):
    j, delta, seconds = stroke[:3]
    if len(stroke)==4:
        require(stroke[3]=="absolute" and j in (1,3),"invalid fixed stroke")
        delta = int(delta-p[j-1])
        require(0<abs(delta)<=min(50,seconds*tr.rate),"fixed stroke exceeds range or rate")
    target = p[:5].copy()
    target[j-1] += delta
    review_path(tr,p,target,region)
    q = tr.q(target)
    encoded = tr.a.encode([q], names=NAMES, units="absolute_rad", model_sha=URDF,
                          local=np.array(region["arm_pulse"]))[0]
    require(np.array_equal(encoded,target), "joint round trip")
    f = tr.fk(target).tolist()
    return dict(start=p.tolist(),pulse=target.tolist(),target_rad=q.tolist(),urdf=URDF,
                goal=f,rounded_fk=f,duration_s=seconds,joint_id=j,delta=delta,
                margins=margins(tr,target))


def preview(tr, start, req):
    paths = {}
    info = {}
    p = start.copy()
    for label,stroke in specs(req).items():
        row = relative(tr,p,stroke,req["region"])
        paths[label]=[row]
        info[label]=dict(source="SINGLE_JOINT_TEST",start_margin=margins(tr,p),
                         delta_mm=((np.asarray(row["goal"])-tr.fk(p))[:3,3]*1000).tolist())
        p[:5] = row["pulse"]
    return paths,info
