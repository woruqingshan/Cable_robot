"""Caliper diagnostics and J3 sweeps without assuming pose redundancy."""
import gzip
from itertools import combinations
from scipy.spatial.transform import Rotation
from deployment.local.phase20 import plan, margin
from deployment.local.phase1_trajectory import pose_error
from .common import replay, pilot, save, actions, goals, perf_counter, np, json, PRIVATE


def matched(data):
    T = Rotation.from_rotvec([r["rotvec"] for r in data])
    x = np.array([r["xyz"] for r in data])
    q = np.array([r["q"] for r in data])
    y = np.array([r["H"] for r in data])
    i,j = np.triu_indices(len(data),1)
    pos = np.linalg.norm(x[i]-x[j],axis=1)*1000
    ang = (T[i].inv()*T[j]).magnitude()
    err = np.abs(y[i]-y[j]).mean(1)
    dq = abs(q[i]-q[j])
    m = np.array([r["M1"] for r in data])
    np.savez(PRIVATE/f"pairs{len(data)}.npz",i=i,j=j,mm=pos,angle=ang,dq=dq,
             dmargin=m[i]-m[j],dH=y[i]-y[j])
    out = []
    for mm in (None,2,5,10):
        for rad in (None,.05,.10,.20):
            mask = (pos<=(mm or np.inf)) & (ang<=(rad or np.inf))
            def avg(v):
                return float(np.mean(v[mask])) if mask.any() else None
            out.append(dict(mm=mm,rad=rad,n=int(mask.sum()),pos=avg(pos),angle=avg(ang),
                            norm_q=avg(np.linalg.norm(dq/4.18,axis=1)),mad_H=avg(err),
                            margin=avg(abs(m[i]-m[j]))))
    return out


def historical(path):
    with gzip.open(path,"rt") as f:
        raw = list(map(json.loads,f))
    stats = {}
    for key in ("old","new"):
        accepted = [s for r in raw for s in r[key] if s["ik"]]
        first = []
        for r in raw:
            for i,z in enumerate(r[key]):
                if not z['ik'] or 'reject' in z or z['round_err'][0]>.005 or z['round_err'][1]>.1:
                    if z.get('j3'):
                        first.append(i+1)
                    break
        stats[key] = dict(accepted=len(accepted),j3=sum(z.get('j3',False) for z in accepted),
                          first_j3=np.bincount(first,minlength=11)[1:].tolist())
    return stats


if __name__=='__main__':
    start = perf_counter()
    replay.init()
    tr = replay.tr
    a = actions()
    old,new = [498,764,14,218,498],[498,653,232,232,498]
    samples = []
    for p in (old,new):
        for j in (2,14,32,100,180,232,250):
            u = np.array(p)
            u[2] = j
            T = tr.fk(u)
            err = pose_error(T,tr.fk(p))
            hs = [plan(tr,u,goals(T,row))["H"] for row in a]
            samples.append(dict(j2=p[1],j3=j,limit_rad=float(2.09-abs(tr.q(u)[2])),
                                dmm=err[0]*1000,angle=err[1],H=np.mean(hs),lengths=hs))
    print([(z["j2"],z["j3"],round(z["H"],2)) for z in samples])
    save("pairs",matched(pilot()),dict(history=historical(PRIVATE.parent/"history.gz"),
         sweep=samples),start,dict(radius=18,pose="SO3",matched="inclusive"))

