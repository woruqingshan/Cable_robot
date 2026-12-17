"""Stationary-window diagnostics only. Never substitute a filtered motion sample."""
import numpy as np

from deployment.local.phase1_supervised import require


def stationary_report(pulses):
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
    require(np.max(error)<=5,"stationary excursion")
    require(np.max(error[:,5])<=3,"gripper drift")
    transient = error>3
    require(not transient[[0,-1]].any(),"unconfirmed boundary spike")
    i,j = np.where(transient)
    require(np.all(error[i-1,j]<=2) and np.all(error[i+1,j]<=2),
            "unconfirmed recovery")
    require(np.all(np.diff(i)>=3),"clustered spikes")
    windows = np.lib.stride_tricks.sliding_window_view(p,5,axis=0)
    median = np.median(windows,axis=-1)
    require(np.max(np.abs(median-origin))<=2,"sustained stationary drift")
    # At most 2% anomalous frames in any 60 s block at the configured 10 Hz.
    flags = transient.any(axis=1).astype(int)
    block = min(600,len(p))
    require(np.max(np.convolve(flags,np.ones(block,dtype=int),"valid"))<=.02*block,
            "excess spike density")
    return dict(baseline=origin.tolist(),
                adjacent_gt3=(np.abs(np.diff(p,axis=0))>3).sum(axis=0).tolist(),
                isolated=transient.sum(axis=0).tolist(),
                max_offset=error.max(axis=0).tolist(),
                median_drift=np.abs(median-origin).max(axis=0).tolist())
