"""Growing pulse boxes. Grouped prediction is by box, not image scene."""
from multiprocessing import Pool
from deployment.local.phase20 import configurations, plan, metrics
from .common import replay, actions, pilot, goals, PRIVATE, perf_counter, save, np, json
from .pairs import matched
from .splits import rho


def evaluate(job):
    radius,i,p,a,previous = job
    tr = replay.tr
    path = PRIVATE/f"region{radius}_{i}.json"
    if path.exists():
        return json.loads(path.read_text())
    start = perf_counter()
    T = tr.fk(p)
    m = metrics(tr,p,np.array([1.,0.,0.]))
    def length(targets):
        return plan(tr,p,targets)["H"]
    h = previous if previous is not None else [length(goals(T,x)) for x in a]
    synth = []
    for axis in np.eye(3):
        for sign in (1,-1):
            for mm in (5,10,20,30):
                targets = np.tile(T,(10,1,1))
                targets[:,:3,3] += np.arange(1,11)[:,None]*axis*sign*mm/10000
                synth.append(length(targets))
    m.update(radius=radius,H=h,synth=synth,seconds=perf_counter()-start)
    path.write_text(json.dumps(m))
    return m


def cv(data):
    y = np.array([np.mean(r["H"][2:]) for r in data])
    group = np.array([r["radius"] for r in data])
    out = {}
    for keys in (["xyz"],["rotvec"],["xyz","rotvec"],["xyz","rotvec","q","margins"]):
        X = np.array([np.concatenate([r[k] for k in keys]) for r in data])
        errors = []
        for g in np.unique(group):
            train = group!=g
            x = (X-X[train].mean(0))/X[train].std(0)
            w = np.linalg.solve(x[train].T@x[train]+np.eye(x.shape[1]),x[train].T@y[train])
            errors.append(np.mean(abs(y[~train]-y[train].mean()-x[~train]@w)))
        out["+".join(keys)] = errors
    return out


def correlation(x,y):
    return float(rho(x,y)) if np.ptp(x)*np.ptp(y) else None


if __name__=="__main__":
    start = perf_counter()
    a = actions()
    replay.init()
    jobs = [(18,i,np.array(m["pulse"]),a,m["H"]) for i,m in enumerate(pilot())]
    for r in (36,60,100):
        ps = configurations(replay.tr,np.array([498,653,232,232,498]),50,26+r,r)
        jobs.extend((r,i,p,a,None) for i,p in enumerate(ps))
    with Pool(6,initializer=replay.init) as pool:
        data = pool.map(evaluate,jobs,chunksize=1)
    table = []
    for radius in (18,36,60,100):
        rows = [m for m in data if m["radius"]==radius]
        h = np.array([m["H"] for m in rows])
        s = np.array([m["synth"] for m in rows]).reshape(50,6,4)
        v = h[:,:2].mean(1)
        for j,d in enumerate(["+X","-X","+Y","-Y","+Z","-Z"]):
            z = s[:,j,:]
            table.append(dict(radius=radius,axis=d,real_mean=h.mean(),real_probe=correlation(v,h[:,2:].mean(1)),
                same=correlation(z[:,1],z[:,2:].mean(1)),other=correlation(z[:,1],np.delete(s,j,axis=1).mean((1,2))),
                vla_to_axis=correlation(v,z.mean(1)),**{f"H{mm}":val for mm,val in zip([5,10,20,30],z.mean(0))}))
    save("regions",table,dict(cv_mae=cv(data),matched=matched(data),jobs_s=sum(r["seconds"] for r in data)),
         start,dict(seed="26+radius except 18=26",workers=6,n=200))

