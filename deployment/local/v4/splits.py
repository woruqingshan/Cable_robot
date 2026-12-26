from itertools import combinations
from scipy.stats import rankdata, kendalltau
from .common import IDS, pilot, save, perf_counter, np, OUT


def rho(x,y):
    a,b = (rankdata(z,axis=-1)-((x.shape[-1]+1)/2) for z in (x,y))
    denom = np.linalg.norm(a,axis=-1)*np.linalg.norm(b,axis=-1)
    with np.errstate(invalid="ignore"):
        return np.sum(a*b,axis=-1)/denom


def gain(x,y,k):
    cut = np.sort(x)[-k]
    # Uniform tie-breaking at the boundary.
    return (y[x>cut].sum()+(k-sum(x>cut))*y[x==cut].mean())/k-y.mean()


def summary(values):
    v = np.array([x for x in values if x is not None])
    return dict(n=len(v),undefined=1-len(v)/len(values),mean=v.mean(),median=np.median(v),
                std=v.std(),positive=np.mean(v>0)) if len(v) else dict(n=0,undefined=1.)


def main():
    start = perf_counter()
    data = pilot()
    h = np.array([r["H"] for r in data])
    assert h.shape==(50,9) and h.sum()==3131 and (h==10).sum()==127
    rng = np.random.default_rng(26)
    idx = rng.integers(0,50,(1000,50))
    rows = []
    for size in range(1,5):
        for ids in combinations(range(9),size):
            x = h[:,ids].mean(1)
            y = np.delete(h,ids,axis=1).mean(1)
            row = dict(probe=".".join(str(i+1) for i in ids),size=size)
            for j,z in enumerate([np.array([r[k] for r in data]) for k in ("M1","M2","M3")]+[x],1):
                ok = np.ptp(z)>0 and np.ptp(y)>0
                row[f"r{j}"] = round(float(rho(z,y)),6) if ok else None
                row[f"tau{j}"] = round(float(kendalltau(z,y)[0]),6) if ok else None
            boots = rho(x[idx],y[idx])
            good = boots[np.isfinite(boots)]
            row["valid_boot"] = len(good)
            row["lo"],row["hi"] = np.round(np.percentile(good,[2.5,97.5]),5) if len(good) else (None,None)
            for k in (1,3,5,10,20,30,40,50):
                row[f"gain{k}"] = round(gain(x,y,k),6)
            rows.append(row)
    assert abs(rows[9]['r4']-.78086)<1e-5
    report = {}
    for size in range(1,5):
        subset = [r for r in rows if r["size"]==size]
        report[size] = {key:summary([r[key] for r in subset]) for key in
                        ["r4","tau4","gain5","r1","r2","r3"]}
        print(size,report[size]["r4"],report[size]["gain5"]["mean"])
    for col,label in [(0,"observation"),(2,"seed")]:
        keys=np.array(IDS)[:,col]
        report[label]={}
        for k in np.unique(keys):
            x,y=h[:,keys==k].mean(1),h[:,keys!=k].mean(1)
            report[label][str(k)] = rho(x,y) if np.ptp(x)*np.ptp(y)>0 else None
    print(rows[9],report["observation"],report["seed"])
    save("splits",rows,report,start,dict(seed=26,boot=1000,ids=IDS,top_k="tie expectation"))
    (OUT/"splits/matrix.csv").write_text("pulse,M1,M2,M3,H1,H2,H3,H4,H5,H6,H7,H8,H9\n"+"".join(
        " ".join(map(str,r["pulse"]))+","+",".join(map(str,[r["M1"],r["M2"],r["M3"],*r["H"]]))+"\n" for r in data))


if __name__=="__main__":
    main()

