"""Stationary-window diagnostics only. Never substitute a filtered motion sample."""
import numpy as np

from deployment.local.phase1_supervised import require


def stationary_optical_evidence(rows, path):
    """Keep only timed measurements around exceptional static readings."""
    import json
    times = set()
    for block in [*rows, np.vstack(rows)]:
        p = block[:,3:]
        baseline = np.median(p[:11],axis=0)
        for i in np.flatnonzero(np.max(abs(p-baseline),axis=1)>5):
            times.add(int(block[i,2]))
    selected = {str(t):[] for t in times}
    if times:
        with path.open() as f:
            for line in f:
                if not line.endswith("\n"):
                    continue
                r = json.loads(line)
                if r.get("kind")!="frame":
                    continue
                point = r.get("point") or {}
                if point.get("xyz") and point["inliers"]>=9 and abs(r["stamp"]-r["depth_stamp"])<=50_000_000:
                    for t in times:
                        if abs(r["t"]-t)<=450_000_000:
                            selected[str(t)].append([r["t"],*point["uv"],*point["xyz"]])
    return selected


def confirm_static_point(evidence, stamp):
    measurements = np.asarray(evidence.get(str(int(stamp)),[]),float)
    require(measurements.ndim==2 and measurements.shape[1]==6 and len(measurements)>=8
            and np.isfinite(measurements).all(), "no independent static evidence")
    dt=(measurements[:,0]-stamp)/1e6
    require(np.all(np.diff(dt)>0) and max(abs(dt))<=450 and min(abs(dt))<=50
            and dt[0]<=-250 and dt[-1]>=250 and max(np.diff(dt))<=200
            and min(abs(dt[dt<0]),default=999)<=100
            and min(dt[dt>0],default=999)<=100, "optical coverage")
    xyz=measurements[:,3:]
    require(np.linalg.norm(np.ptp(measurements[:,1:3],axis=0))<=.3
            and np.max(np.linalg.norm(xyz-np.median(xyz,axis=0),axis=1))<=1.2,
            "optical movement")


def diagnose(pulses, stamps=None, evidence=None, bounds=None):
    """Classify resting endpoints, not transient physical immobility or motion samples."""
    p = np.asarray(pulses)
    require(p.ndim==2 and p.shape[1]==6 and len(p)>=20 and p.dtype.kind=="i",
            "invalid stationary readings")
    p = p.astype(np.int64)
    limits = np.array([[2,998]]*5+[[0,1000]])
    if bounds is not None:
        b = np.asarray(bounds)
        require(b.shape==(5,2) and b.dtype.kind=="i" and np.all(b[:,0]<=b[:,1]),
                "invalid static limits")
        limits[:5,0] = np.maximum(limits[:5,0], b[:,0])
        limits[:5,1] = np.minimum(limits[:5,1], b[:,1])
    reasons, events, pairs = [], [], []
    def reject(kind, why):
        if (kind,why) not in reasons:
            reasons.append((kind,why))
    margin = np.minimum(p-limits[:,0],limits[:,1]-p)
    if margin.min()<0:
        reject("FEEDBACK_FAULT","stationary joint limit")
    ts = None if stamps is None else np.asarray(stamps)
    if ts is not None and (ts.shape!=(len(p),) or ts.dtype.kind not in "iu" or
                           np.any(np.diff(ts)<=0) or np.any(np.diff(ts)>500_000_000)):
        reject("FEEDBACK_FAULT","invalid feedback timing")
        ts = None
    origin = np.median(p[:11],axis=0)
    error = abs(p-origin)
    transient = error>3
    indices = np.argwhere(transient)
    flags = transient.any(axis=1).astype(int)
    block = min(600,len(p))
    peak = int(np.max(np.convolve(flags,np.ones(block,dtype=int),"valid")))
    if peak>.02*block:
        reject("FEEDBACK_FAULT","excess spike density")
    windows = np.lib.stride_tricks.sliding_window_view(p,5,axis=0)
    drift = np.abs(np.median(windows,axis=-1)-origin).max(axis=0)
    if drift.max()>2:
        reject("PERSISTENT_DEVIATION","sustained stationary drift")
    for i,j in indices.tolist():
        row = dict(index=i, joint=j+1 if j<5 else 10, pulse=int(p[i,j]),
                   margin=int(margin[i,j]), offset=float(error[i,j]),
                   optical="not required", classification="ISOLATED_MEASUREMENT_OUTLIER",
                   reasons=[])
        events.append(row)
        def fail(kind, why):
            if not row["reasons"]:
                row["classification"] = kind
            row["reasons"].append(why)
            reject(kind,why)
        if j==5:
            fail("FEEDBACK_FAULT","gripper drift")
        if i==0 or i==len(p)-1:
            fail("INSUFFICIENT_EVIDENCE","unconfirmed boundary spike")
            continue
        near = transient[max(0,i-2):i+3]
        if near.sum()>near[:,j].sum():
            fail("CORRELATED_ANOMALY","clustered spikes")
        if transient[i-1,j] or transient[i+1,j]:
            fail("PERSISTENT_DEVIATION","consecutive deviations")
        if max(error[i-1,j],error[i+1,j])>2:
            fail("INSUFFICIENT_EVIDENCE","unconfirmed recovery")
        if i+2<len(p) and transient[i+2,j]:
            # Preserve the previously validated two-event J3 pattern only.
            if j!=2 or i<5 or i+7>=len(p) or (p[i,j]-origin[j])*(p[i+2,j]-origin[j])<=0:
                fail("INSUFFICIENT_EVIDENCE","clustered spikes")
            else:
                quiet = np.r_[i-5:i,i+1,i+3:i+8]
                if (transient[i-5:i+8].sum()!=2 or np.count_nonzero(error[quiet,j]>2)>1
                        or np.max(abs(np.median(p[quiet],axis=0)-origin))>1):
                    fail("INSUFFICIENT_EVIDENCE","unconfirmed J3 pair")
                else:
                    pairs.append([i,i+2])
        if error[i,j]>5:
            row["optical"] = "unknown"
            if error[i,j]!=6 or i<5 or i+5>=len(p) or ts is None:
                fail("INSUFFICIENT_EVIDENCE","stationary excursion")
                continue
            # Independent pre/post rest around a single short event. Require
            # reserve for an equal error on either side, even near a limit.
            q = np.r_[i-5:i,i+1:i+6]
            reserve = min(origin[j]-limits[j,0],limits[j,1]-origin[j])
            if reserve <= error[i,j] or min(margin[i-1:i+2,j])<=0:
                fail("FEEDBACK_FAULT","insufficient joint margin")
            if (max(np.diff(ts[i-5:i+6]))>150_000_000 or min(np.diff(ts[i-5:i+6]))<50_000_000
                    or error[q].max()>3 or transient[i].sum()!=1
                    or max(error[i-1,j],error[i+1,j])>1
                    or any(np.max(abs(np.median(p[k],axis=0)-origin))>1
                           for k in (q[:5],q[5:]))):
                fail("INSUFFICIENT_EVIDENCE","unconfirmed static excursion")
            try:
                confirm_static_point(evidence or {},int(ts[i]))
                row["optical"] = "rest_supported_transient_unresolved"
            except ValueError as exc:
                fail("MECHANICAL_MOTION_SUSPECTED" if str(exc)=="optical movement"
                     else "INSUFFICIENT_EVIDENCE",str(exc))
    return dict(baseline=origin.tolist(),recovered_j3_pairs=pairs,events=events,
                classification=reasons[0][0] if reasons else
                ("ISOLATED_MEASUREMENT_OUTLIER" if events else "NORMAL"),
                reasons=[list(x) for x in reasons],max_window_count=peak,
                optical_j4_indices=[e["index"] for e in events if e["joint"]==4
                                    and not e["reasons"] and e["offset"]>5],
                adjacent_gt3=(np.abs(np.diff(p,axis=0))>3).sum(axis=0).tolist(),
                isolated=transient.sum(axis=0).tolist(), max_offset=error.max(axis=0).tolist(),
                median_drift=drift.tolist())


def stationary_report(pulses, stamps=None, evidence=None, bounds=None):
    report = diagnose(pulses,stamps,evidence,bounds)
    require(not report["reasons"], ", ".join(r[1] for r in report["reasons"]))
    return report


def diagnose_windows(health, bounds=None):
    blocks = [np.asarray(w["rows"]) for w in health["windows"]]
    return [diagnose(a[:,3:],a[:,2],health.get("optical"),bounds)
            for a in blocks+[np.vstack(blocks)]]
