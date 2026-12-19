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


def stationary_report(pulses, stamps=None, evidence=None):
    """Validate a complete, command-free series including the window boundary.

    ±3 from a fixed baseline is the normal band. A single 4-5 Pulse
    excursion must be bracketed by samples within 2. The five-sample median
    must stay within 2 of the initial baseline, including slow drift.
    """
    p = np.asarray(pulses)
    require(p.ndim==2 and p.shape[1]==6 and len(p)>=20 and p.dtype.kind=="i",
            "invalid stationary readings")
    require(np.all((p[:,:5]>=2)&(p[:,:5]<=998)) and np.all((p[:,5]>=0)&(p[:,5]<=1000)),
            "stationary joint limit")
    origin = np.median(p[:11],axis=0)
    error = np.abs(p-origin)
    corroborated = []
    for i,j in zip(*np.where(error>5)):
        require(stamps is not None and evidence and j==3 and error[i,j]==6
                and 5<=i<len(p)-5, "stationary excursion")
        # Exactly one exceptional J4 sample, never a group of excursions.
        quiet = np.r_[i-5:i,i+1:i+6]
        require(np.max(error[quiet])<=3 and np.count_nonzero(error[i]>3)==1
                and np.max(abs(p[[i-1,i+1],j]-origin[j]))<=1
                and np.max(abs(np.median(p[quiet],axis=0)-origin))<=1,
                "unconfirmed static excursion")
        confirm_static_point(evidence,stamps[i])
        corroborated.append(int(i))
    require(np.max(error[:,5])<=3,"gripper drift")
    transient = error>3
    require(not transient[[0,-1]].any(),"unconfirmed boundary spike")
    i,j = np.where(transient)
    require(np.all(error[i-1,j]<=2) and np.all(error[i+1,j]<=2),
            "unconfirmed recovery")
    # Only resting J3 has paired optical evidence for a one-frame return
    # between two excursions. Retain all raw samples and fail other clusters.
    pairs = []
    for k in np.flatnonzero(np.diff(i)<3):
        a,b = int(i[k]),int(i[k+1])
        require(b-a==2 and j[k]==j[k+1]==2 and a>=5 and b+5<len(p)
                and (p[a,2]-origin[2])*(p[b,2]-origin[2])>0,
                "clustered spikes")
        # Demand five quiet frames on both sides, no additional outliers,
        # no other channel above its normal band and no shifted local center.
        quiet = np.r_[a-5:a, a+1, b+1:b+6]
        require(transient[a-5:b+6].sum()==2
                and np.count_nonzero(error[quiet,2]>2)<=1
                and np.max(np.abs(np.median(p[quiet],axis=0)-origin))<=1,
                "unconfirmed J3 pair")
        pairs.append([a,b])
    windows = np.lib.stride_tricks.sliding_window_view(p,5,axis=0)
    median = np.median(windows,axis=-1)
    require(np.max(np.abs(median-origin))<=2,"sustained stationary drift")
    # At most 2% anomalous frames in any 60 s block at the configured 10 Hz.
    flags = transient.any(axis=1).astype(int)
    block = min(600,len(p))
    require(np.max(np.convolve(flags,np.ones(block,dtype=int),"valid"))<=.02*block,
            "excess spike density")
    return dict(baseline=origin.tolist(), recovered_j3_pairs=pairs,
                optical_j4_indices=corroborated,
                adjacent_gt3=(np.abs(np.diff(p,axis=0))>3).sum(axis=0).tolist(),
                isolated=transient.sum(axis=0).tolist(),
                max_offset=error.max(axis=0).tolist(),
                median_drift=np.abs(median-origin).max(axis=0).tolist())
