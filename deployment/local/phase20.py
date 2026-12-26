"""Offline pose-prefix comparisons. No collision certification or command output."""
from time import perf_counter
from collections import Counter
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import spearmanr
from deployment.local.phase1_trajectory import pose_error, strict
from deployment.local.phase1_adapter import NAMES, URDF
from workspace_analysis.retargeting.source_action import interpret_step, source_goal


def configurations(tr, center, count, seed, radius=18, specified=()):
    rng = np.random.default_rng(seed)
    result = []
    for p in specified:
        tr.q(p)
        result.append(tuple(p))
    for p in center + rng.integers(-radius,radius+1,size=(20*count,5)):
        if len(result) >= count:
            break
        try:
            tr.q(p)
        except ValueError:
            continue
        if tuple(p) not in result:
            result.append(tuple(p))
    if len(result) != count:
        raise ValueError("insufficient distinct feasible samples")
    return np.asarray(result)


def margin(q, limits):
    lo,hi = limits.T
    return np.minimum(q-lo,hi-q)/(hi-lo)


def metrics(tr,p,direction):
    q = tr.q(p)
    limits = tr.a.limits
    # Position only, m/rad. One-sided at a joint bound.
    def column(d):
        a,b = (np.clip(q+s*d,*limits.T) for s in (1,-1))
        return (tr.ik.tcp(a)[:3,3]-tr.ik.tcp(b)[:3,3])/np.linalg.norm(a-b)
    J = np.column_stack([column(d) for d in np.eye(5)*1e-5])
    sv = np.linalg.svd(J,compute_uv=False)
    norm = np.linalg.norm(direction)
    if norm == 0:
        raise ValueError("zero direction")
    u = np.asarray(direction)/norm
    pose = tr.fk(p)
    return dict(pulse=p.tolist(), q=q.tolist(), xyz=pose[:3,3].tolist(),
                rotvec=Rotation.from_matrix(pose[:3,:3]).as_rotvec().tolist(),
                margins=margin(q,limits).tolist(), M1=float(margin(q,limits).min()),
                M2=float(sv.prod()), singular=sv.tolist(), M3=float(np.linalg.norm(u@J)))


def goals(start,actions):
    """Freeze cumulative source goals, identity base map. Never rebase after rounding."""
    pose = start
    out = []
    for i,row in enumerate(actions):
        pose = source_goal(pose,interpret_step(row,i))
        out.append(pose)
    return out


def candidates(tr,target,q,policy):
    sol = tr.ik.solve(target,q)
    if not sol.accepted:
        return [],sol.failure_reason,None
    continuous = np.asarray(sol.q_rad)
    if policy == "baseline":
        try:
            pulses = tr.a.encode([continuous],names=NAMES,units="absolute_rad",model_sha=URDF)
        except ValueError:
            return [],"encoding",continuous
    else:
        nearest = np.rint(tr.a.init+continuous/tr.a.scale).astype(int)
        eye = np.eye(5,dtype=int)
        pulses = nearest+np.vstack([np.zeros(5,int),eye,-eye])
    choices = []
    for p in pulses:
        try:
            actual = tr.q(p)
        except ValueError:
            continue
        T = tr.ik.tcp(actual)
        err = pose_error(target,T)
        if strict(err):
            choices.append(dict(p=p,q=actual,err=err,margin=float(margin(actual,tr.a.limits).min()),
                                quant=pose_error(tr.ik.tcp(continuous),T)))
    return choices,"quantized_fk",continuous


def plan(tr,p,targets,policy="baseline",K=1):
    """K includes current step. Recede after each decision; greedy tail rollouts."""
    if policy not in ("baseline","local_optimal","joint_margin","future_aware") or K not in (1,3,5):
        raise ValueError("unknown strategy or horizon")
    start = perf_counter()
    q = prior = tr.q(p)
    steps,reason,examined = [],None,0
    def cost(c,prev):
        return c["err"][0]/.005+c["err"][1]/.1+np.linalg.norm(c["q"]-prev)
    for i,target in enumerate(targets):
        pool,fail,continuous = candidates(tr,target,q,policy)
        examined += len(pool)
        if not pool:
            reason = fail
            break
        def score(c):
            nonlocal examined
            value = cost(c,prior)
            if policy == "joint_margin":
                value -= 10*c["margin"]
            horizon = 1
            if policy == "future_aware":
                prev = c["q"]
                for t in targets[i+1:i+K]:
                    nxt,_,_ = candidates(tr,t,prev,policy)
                    examined += len(nxt)
                    if not nxt:
                        break
                    best = min(nxt,key=lambda x:cost(x,prev))
                    value += cost(best,prev)
                    prev = best["q"]
                    horizon += 1
            return -horizon,value
        pick = min(pool,key=score)
        steps.append(dict(pulse=pick["p"].tolist(),error=pick["err"],quant=pick["quant"],
                          margin=pick["margin"],motion=float(np.linalg.norm(pick["q"]-prior)),
                          valid=len(pool)))
        prior = pick["q"]
        q = continuous if policy=="baseline" else prior
    return dict(H=len(steps),fraction=len(steps)/len(targets),failure=reason,steps=steps,
                min_margin=min([float(margin(tr.q(p),tr.a.limits).min())]+[s["margin"] for s in steps]),
                joint_path=sum(s["motion"] for s in steps),valid_examined=examined,
                elapsed_s=perf_counter()-start)


def summarize(rows):
    h = np.array([r["H"] for r in rows])
    return dict(n=len(h),prefix=[int(sum(h>=k)) for k in (1,3,5,6,10)],mean=float(h.mean()),
                conditional10=float(np.mean(h[h>0]>=10)) if any(h) else None,
                histogram=np.bincount(h,minlength=11).tolist(),
                failures=dict(Counter(r["failure"] for r in rows if r["failure"])),
                seconds=sum(r["elapsed_s"] for r in rows))


def associations(rows):
    # One response per initial configuration on disjoint evaluation sequences.
    return {k:float(spearmanr([r[k] for r in rows],[r["holdout"] for r in rows])[0])
            if len({r[k] for r in rows})>1 and len({r["holdout"] for r in rows})>1 else None for k in ("M1","M2","M3","probe")}
