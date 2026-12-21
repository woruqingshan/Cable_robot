"""Causal decisions only. A retrospective explanation cannot clear a STOP."""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class Policy:
    gripper: int = 3
    reversal: int = 3
    excursion: int = 5
    gap_ns: int = 500_000_000
    fresh_ns: int = 300_000_000
    stable_range: int = 2
    settling_s: float = 2.
    settled_samples: int = 4
    track: int = 4
    path_pulse: int = 12
    path_m: float = .010
    path_rad: float = .10
    endpoint_m: float = .012
    endpoint_rad: float = .15
    stall_delta: int = 10
    stall_progress: int = 3
    post_rest: int = 3
    optical_gap_ms: float = 200.
    post_seconds: float = 1.8


POLICY = Policy()


def raw_decision(start, target, sample, bounds, previous=None):
    """One group at a time; never infer an isolated spike from one observation."""
    s,t,p,b=map(np.asarray,(start,target,sample,bounds))
    if (s.shape!=(6,) or t.shape!=(5,) or p.shape!=(6,) or b.shape!=(5,2)
            or p.dtype.kind not in "iu" or np.any((p<0)|(p>1000))):
        return dict(stop=True,reason="invalid feedback",kind="FEEDBACK_FAULT")
    lo,hi=b.T
    d=t-s[:5]
    active=d!=0
    e=p[:5]-s[:5]
    outside=(p[:5]<lo)|(p[:5]>hi)
    reverse=active & (e*np.sign(d)<-POLICY.reversal)
    excursion=(p[:5]<np.minimum(t,s[:5])-POLICY.excursion)|(p[:5]>np.maximum(t,s[:5])+POLICY.excursion)
    hold=~active & (abs(e)>POLICY.gripper)
    def ids(mask):
        return (1+np.flatnonzero(mask)).tolist()
    def decision(kind,reason=None):
        return dict(stop=reason is not None,kind=kind,reason=reason,active=ids(active),
                    held=ids(~active),excursions=ids(excursion),held_offsets=ids(hold),
                    min_margin=int(np.minimum(p[:5]-lo,hi-p[:5]).min()),
                    confirmation_wait_ms=0)
    if outside.any() or abs(p[5]-s[5])>POLICY.gripper:
        return decision("BOUND_OR_GRIPPER","local range or gripper drift")
    if reverse.any():
        return decision("ACTIVE_REVERSE","reverse motion")
    if (hold|excursion).sum()>1:
        return decision("CORRELATED_ANOMALY","correlated excursion")
    if (excursion & active).any():
        return decision("ACTIVE_OVERSHOOT","unexpected excursion")
    if hold.any() and previous is not None:
        old=np.asarray(previous)[:5]-s[:5]
        if np.any(hold & (abs(old)>POLICY.gripper) & (old*e>0)):
            return decision("PERSISTENT_DEVIATION","persistent held drift")
    if (excursion & ~active).any():
        # No certified physical speed/braking bound to justify waiting 100 ms.
        return decision("HELD_UNCONFIRMED","unexpected excursion")
    return decision("HELD_WATCH" if hold.any() else "NORMAL")


def outcomes(completed, *, reached=None, optical=None, stop=False, feedback_fault=False):
    labels=["MOTION_COMPLETED" if completed else "MOTION_INTERRUPTED"]
    if completed and reached is False:
        labels.extend(["TRACKING_ERROR","TARGET_NOT_REACHED"])
    if optical is False:
        labels.append("MEASUREMENT_INVALID")
    if feedback_fault:
        labels.append("FEEDBACK_FAULT")
    if stop:
        labels.append("SAFETY_STOP")
    return labels
