"""Offline I5 fixed-target analysis. No ROS publishers or commands."""
import gzip
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial.distance import pdist
from deployment.local.phase16i_analysis import endpoint


def segments(events):
    starts = [i for i,e in enumerate(events) if e['event']=='dispatch_intent']
    for i,j in zip(starts,starts[1:]+[len(events)]):
        block = events[i:j]
        if not any(e['event']=='published' for e in block):
            continue
        yield block[:next((k+1 for k,e in enumerate(block)
                           if e['event']=='optical_end'),len(block))]


def stats(rows):
    y = np.array([r['end'] for r in rows])
    err = rows[0]['target']-y
    p = np.array([r['xyz'] for r in rows])
    rot = Rotation.from_matrix([r['R'] for r in rows])
    d = np.linalg.norm(p-p.mean(0),axis=1)
    return dict(n=len(y),mean=y.mean(),median=np.median(y),bias=err.mean(),
                mae=abs(err).mean(),sd=y.std(ddof=1) if len(y)>1 else None,
                bounds=[y.min(),y.max()],span=np.ptp(y),rms=np.sqrt(np.mean(err**2)),
                order=y.tolist(),center=p.mean(0).tolist(),distances=d.tolist(),
                sd_mm=p.std(0,ddof=1).tolist() if len(y)>1 else None,
                rms_mm=np.sqrt(np.mean(d**2)),max_mm=pdist(p).max() if len(y)>1 else None,
                angles_deg=np.degrees((rot.mean().inv()*rot).magnitude()).tolist())


def fit(x,y):
    x,y = np.asarray(x),np.asarray(y)
    b,k = (x-y).mean(),x@y/(x@x)
    def errors(e):
        return dict(mae=abs(e).mean(),rmse=np.sqrt(np.mean(e**2)),errors=e.tolist())
    return dict(b=b,k=k,fixed=errors(x-b-y),proportional=errors(k*x-y))


def collect(root):
    tags = [json.loads(l) for l in (root/'tag.jsonl').open() if l.endswith('\n')]
    for path in sorted(root.glob('*/events.jsonl')):
        ev = [json.loads(l) for l in path.open()]
        for i,block in enumerate(segments(ev),1):
            def first(k):
                return next(e for e in block if e['event']==k)
            t = first('published')['sent_ns']
            settled = first('settled')
            s = settled['mono_ns']
            c = block[0]
            p = [e['raw'] for e in ev if e['event']=='matched_feedback'
                 and t-2e9<=e['raw'][2]<=min(s+2e9,block[-1]['mono_ns'])]
            frames = [dict(t=f['t']-t,tag=f['tag']) for f in tags if t-2e9<=f['t']<=s+2e9]
            for frame in frames:
                for tag in frame['tag']:
                    tag.pop('stamp_ns',None)
            yield dict(label=path.parent.name+str(i),command=c['command'],duration=c['duration'],
                       start=c['measured_start'],online=settled['actual'],settle=s-t,
                       complete=block[-1]['event']=='optical_end',frames=frames,
                       pulse=[[r[0]-p[0][0],r[1]-t,r[2]-t,*r[3:]] for r in p])


def measure(row):
    j,target = next(iter(row['command'].items()))
    j = int(j)
    start = row['start'][j-1]
    p = np.array(row['pulse'])
    s = row['settle']
    late = p[(p[:,2]>=s+5e8)&(p[:,2]<=s+1.8e9),3:]
    valid = row['complete'] and len(late)>=10
    end = np.median(late[:,j-1]) if valid else float(row['online'][j-1])
    a = row['frames']
    v = [f for f in a if f['t']>s]
    before,after = [],[]
    u,rot0,k = endpoint([f for f in a if f['t']<0],before)
    pt,rot,l = endpoint(v,after)
    noise = [np.linalg.norm(np.array(f['tag'][0]['T_camera_tag'])[:3,3]*1000-pt)
             for f in v if len(f['tag'])==1]
    ts = [f['t'] for f in a if f['tag']]
    pair = [min(abs(p[:,2]-t))/1e6 for t in ts if p[0,2]<=t<=p[-1,2]]
    m = [f for f in a if 0<=f['t']<=s]
    return dict(label=row['label'],j=j,seconds=row['duration'],start=start,target=target,
                online=row['online'][j-1],end=end,valid=valid,late_n=len(late),
                error=target-end,actual=end-start,ratio=(end-start)/(target-start),
                xyz=pt.tolist(),R=rot.as_matrix().tolist(),mm=np.linalg.norm(pt-u),
                vector=(pt-u).tolist(),degrees=np.degrees((rot0.inv()*rot).magnitude()),
                endpoint_masks=[before,after],frames=[k,l],noise95=np.percentile(noise,95),gap_ms=max(np.diff(ts))/1e6,
                paired95_ms=np.percentile(pair,95),detection=sum(bool(f['tag']) for f in m)/len(m),
                seq_gaps=int(sum(np.diff(p[:,0])!=1)),settled_s=s/1e9)


def main(root,out):
    fname = out/'traces.json.gz'
    if root:
        with gzip.open(fname,'wt') as f:
            json.dump(list(collect(root)),f)
    with gzip.open(fname,'rt') as f:
        traces = json.load(f)
    rows = [measure(r) for r in traces]
    for r in rows:
        print(r['label'],r['start'],r['target'],r['online'],r['end'],r['valid'],
              *(round(r[k],3) for k in ('mm','noise95','gap_ms','detection')))
    groups = {}
    for t,d in [(261,1),(261,-1),(231,-1)]:
        g = [r for r in rows if r['target']==t and r['actual']*d>0]
        for key,subset in [('all',g),('complete',[r for r in g if r['valid']])]:
            if subset:
                groups[f'{t}/{d}/{key}'] = stats(subset)
    by = {r['label']:r for r in rows}
    matched = [by[k] for k in ('Direction3','A21')]
    result = dict(rows=rows,groups=groups)
    if all(r['valid'] for r in matched):
        result['J3_positive'] = fit([r['target']-r['start'] for r in matched],
                                    [r['actual'] for r in matched])
    neg,pos = by['Direction1'],by['Direction3']
    if neg['valid'] and pos['valid']:
        result['direction'] = dict(pulse=pos['end']-neg['end'],
            mm=np.linalg.norm(np.subtract(pos['xyz'],neg['xyz'])),
            degrees=np.degrees(Rotation.from_matrix(np.array(pos['R']).T@neg['R']).magnitude()))
    (out/'metrics.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    return rows,traces


if __name__=='__main__':
    import sys
    main(Path(sys.argv[2]) if len(sys.argv)>2 else None,Path(sys.argv[1]))
