"""Matched-time comparisons for synthetic Phase 1.5 task-space strokes."""
from copy import deepcopy
import numpy as np
from scipy.spatial.transform import Rotation

from deployment.local.phase14_taskspace import plan_case
from deployment.local.phase1_supervised import require
from deployment.local.phase1_trajectory import pose_error, review_path


def check_segment(tr, origin, spec, i, start, target):
    """Sample pulse-linear interpolation at least once per Pulse and per 1/20 stroke."""
    n = spec["steps"]
    axis = np.asarray(spec["axis"],float)
    axis = axis/np.linalg.norm(axis)
    d = np.asarray(spec["direction"],float)
    dp = (d/np.linalg.norm(d)*spec["mm"]*.001 if spec["mm"] else np.zeros(3))
    m = max(int(np.ceil(20/n)),int(max(abs(np.asarray(target)-start[:5]))))
    samples, errors = [], []
    for t in np.linspace(0.,1.,m+1):
        fraction = (i+t)/n
        ideal = origin.copy()
        ideal[:3,3] += fraction*dp
        rot = Rotation.from_rotvec(axis*np.deg2rad(spec["deg"])*fraction).as_matrix()
        ideal[:3,:3] = (rot@origin[:3,:3] if spec["frame"]=="base_link" else origin[:3,:3]@rot)
        q = np.rint(start[:5]+t*(np.asarray(target)-start[:5])).astype(int)
        actual = tr.fk(q)
        samples.append(actual[:3,3]*1000)
        errors.append(pose_error(ideal,actual))
    pe,re = np.max(errors,axis=0)
    require(pe<=.005 and (spec["mode"]=="position_only" or re<=.10),
            "interpolated task residual")
    return samples, [float(pe),float(re)]


def timed_case(tr,start,spec,region=None):
    base = dict(spec)
    seconds = base.pop("total_s")
    sampling = base.pop("sampling","resolve")
    n = base["steps"]
    require(type(n) is int and n>0 and type(seconds) in (int,float)
            and np.isfinite(seconds) and .8<=seconds/n<=30, "invalid active duration")
    require(sampling in ("resolve","shared20"),"sampling method")
    if sampling=="shared20":
        require(20%n==0, "shared path requires a divisor of 20")
        base["steps"] = 20
    raw = plan_case(tr,start,base,region)
    result = dict(raw,spec=spec,reference_steps=base["steps"],reference_prefix=raw["prefix"],
                  OFFLINE_IK_PASS=False,rows=[],prefix=0,commanded=None,xyz_mm=None)
    if not raw["OFFLINE_IK_PASS"]:
        return result
    p = start.copy()
    x = tr.fk(p)
    points = []
    stride = base["steps"]//n
    for i,template in enumerate(raw["rows"][stride-1::stride]):
        row = deepcopy(template)
        target = np.array(row["pulse"])
        row.update(start=p.tolist(),duration_s=seconds/n)
        try:
            require(max(abs(target-p[:5]))<=tr.rate*row["duration_s"]+1e-9,
                    "matched time exceeds command speed")
            if region is not None:
                review_path(tr,p,target,region)
            samples,err = check_segment(tr,x,spec,i,p,target)
        except ValueError as exc:
            result["rejection"] = dict(step=i+1,error=str(exc),candidate=row)
            return result
        row["max_sample_error_m_rad"] = err
        points.extend(samples)
        result["rows"].append(row)
        result["prefix"] += 1
        p[:5] = target
    result.update(OFFLINE_IK_PASS=True,commanded=raw["commanded"],
                  xyz_mm=np.array([np.min(points,axis=0),np.max(points,axis=0)]).T.tolist())
    return result
