"""Offline paired observation. Host receipt windows, no hardware sync."""
import argparse
import json
from pathlib import Path

import numpy as np


def nominal(report,rows):
    from deployment.local.analyze_phase12_drift import rig
    tr = rig()
    def position(p):
        return tr.fk(p)[:3,3]*1000
    start = np.median(rows[:,3:],axis=0).astype(int).tolist()
    result = dict(median_pose_mm=position(start).tolist(), j3_sensitivity_mm={})
    for j in sorted(set(rows[:,5].tolist())):
        p = start.copy()
        p[2] = j
        result['j3_sensitivity_mm'][j]=(position(p)-position(start)).tolist()
    for e in report["events"]:
        delta = position(e['at'])-position(e['before'])
        e.update(fk_delta_mm=delta.tolist(),fk_norm_mm=float(np.linalg.norm(delta)))
    for i in range(5):
        events=[e for e in report["events"] if abs(e["before"][i]-e["at"][i])>3]
        if events:
            result['J'+str(i+1)] = dict(edges=len(events),paired=sum("peak_px" in e for e in events),
                        return_within_one=sum(e["return_within_one"] for e in events),
                        norm=stats([e['fk_norm_mm'] for e in events]),
                        dz_abs=stats([abs(e['fk_delta_mm'][2]) for e in events]),
                        optical=stats([e['peak_px'] for e in events if 'peak_px' in e]))
    return result


def stats(x):
    if len(x)==0:
        return None
    return dict(zip(("min","median","p95","max","std"),map(float,[*np.percentile(x,[0,50,95,100]),np.std(x)])))


def compare(rows,t,uv,xyz):
    r = np.asarray(rows)
    p = r[:,3:]
    changes = np.abs(np.diff(p,axis=0)).max(1)>3
    valid = (np.diff(r[:,0])==1)&(np.diff(r[:,2])<200_000_000)
    edges = np.where(changes & valid)[0]+1
    events,quiet = [],[]
    for i in range(1,len(p)-1):
        if not valid[i-1]:
            continue
        jump = changes[i-1]
        if not jump and np.any(np.abs(edges-i)<=4):
            continue
        left = r[i-1,2]
        right = r[i,2]
        a = (t>=left-120_000_000)&(t<left)
        b = (t>=left)&(t<=right+150_000_000)
        item = dict(seq=int(r[i,0]),before=p[i-1].tolist(),at=p[i].tolist(),
                    after=p[i+1].tolist() if valid[i] else None)
        if jump:
            mask = abs(p[i]-p[i-1])>3
            item['return_within_one'] = bool(valid[i] and np.all(abs(p[i+1]-p[i-1])[mask]<=1))
        if a.sum()>=2 and b.sum()>=3:
            item.update(peak_px=float(np.linalg.norm(uv[b]-np.median(uv[a],0),axis=1).max()),
                        peak_mm=float(np.linalg.norm(xyz[b]-np.median(xyz[a],0),axis=1).max()),
                        n=int(b.sum()))
            samples=t[a|b]
            gaps=np.diff(np.r_[left-120_000_000,samples,right+150_000_000])
            item["max_gap_ms"]=float(gaps.max()/1e6)
            item["dense"]=bool(gaps.max()<=80_000_000)
        (events if jump else quiet).append(item)
    def peaks(items):
        return {k:stats([x[k] for x in items if k in x]) for k in ('peak_px','peak_mm')}
    dense=[e for e in events if e.get("dense")]
    control=[e for e in quiet if e.get("dense")]
    return dict(dense_jump=peaks(dense),dense_n=len(dense),dense_quiet=peaks(control),
                dense_quiet_n=len(control),edges=len(edges),gaps=int(sum(~valid)),events=events,
                paired=sum('peak_px' in e for e in events),jump=peaks(events),
                quiet=peaks(quiet),quiet_n=sum('peak_px' in e for e in quiet))
def analyze(path,out):
    data = [json.loads(line) for line in path.read_text().splitlines()]
    rows = np.array([x['row'] for x in data if x['kind']=='pulse'])
    frames = [x for x in data if x['kind']=='frame' and rows[0,2]<=x['t']<=rows[-1,2]]
    good = [x for x in frames if (x['point'] or {}).get('xyz')]
    t = np.array([x['t'] for x in good])
    uv,xyz = [np.array([x['point'][key] for x in good]) for key in ['uv','xyz']]
    grid = [x['grid'] for x in data if x['kind']=='grid' and rows[0,2]<=x['t']<=rows[-1,2]]
    report = compare(rows,t,uv,xyz)
    report["nominal"]=nominal(report,rows)
    pix = np.linalg.norm(uv-np.median(uv,0),axis=1)
    drift = np.linalg.norm(xyz-np.median(xyz,0),axis=1)
    report.update(duration_s=(rows[-1,2]-rows[0,2])/1e9,pulse_n=len(rows),
                  pulse_limits=[rows[:,3:].min(0).tolist(),rows[:,3:].max(0).tolist()],
                  median=np.median(rows[:,3:],0).tolist(),
                  frame_n=len(frames),xyz_n=len(t),grid_n=len(grid),detected=sum(bool(g) for g in grid),
                  pitch=stats([g['pitch_mm'] for g in grid if g and 'pitch_mm' in g]),
                  reprojection=stats([g['rms_px'] for g in grid if g]),
                  optical_px=stats(pix),optical_mm=stats(drift),depth=stats(xyz[:,2]),
                  frame_interval_ms=stats(np.diff(t)/1e6),
                  rgb_depth_ms=stats([abs(x['depth_stamp']-x['stamp'])/1e6 for x in good]),
                  commands=sum(x['kind']=='command' for x in data),
                  errors=sum(x['kind']=='error' for x in data))
    out.mkdir(parents=True,exist_ok=True)
    (out/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(3,1,figsize=(12,6),sharex=True,constrained_layout=True)
    x=(rows[:,2]-rows[0,2])/1e9
    u=(t-rows[0,2])/1e9
    axes[0].plot(x,rows[:,3:]-np.median(rows[:,3:],0),lw=.8)
    axes[0].legend(['J1','J2','J3','J4','J5','G10'],ncol=6,loc='upper right')
    axes[1].plot(u,pix,c='#067e75',lw=.7)
    axes[2].plot(u,xyz[:,2]-np.median(xyz[:,2]),c='#2361aa',lw=.7)
    for ax,label in zip(axes,('Pulse - median','Image offset (px)','Depth delta (mm)')):
        for event in report['events']:
            ax.axvline(x[rows[:,0]==event['seq']][0],alpha=.18,c='#c14b22')
        ax.set_ylabel(label)
    axes[0].set_title('Static D405 housing | orange lines: consecutive Pulse change > 3')
    axes[-1].set_xlabel('Host monotonic time (s)')
    fig.savefig(out/'static.png',dpi=140)
    plt.close(fig)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path",type=Path)
    parser.add_argument("out",type=Path)
    args=parser.parse_args()
    analyze(args.path,args.out)
