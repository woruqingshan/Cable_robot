import numpy as np
from scipy.spatial.transform import Rotation

def endpoint(frames, audit=None):
    tags=[f['tag'][0] for f in frames if len(f['tag'])==1]
    good=[x for x in tags if x['id']==0 and x['front'] and not x['ambiguous'] and x['rms_px']<.5 and min(x['edges_px'])>20]
    if len(good)<15:raise ValueError('short endpoint '+str(len(good)))
    a=np.array([x['T_camera_tag'] for x in good])
    p=a[:,:3,3]*1000
    err=np.linalg.norm(p-np.median(p,0),axis=1)
    keep=err<=np.median(err)+max(.3,4.45*np.median(abs(err-np.median(err))))
    rot=Rotation.from_matrix(a[:,:3,:3])
    keep &= (rot.mean().inv()*rot).magnitude()<np.deg2rad(5)
    if keep.sum()<15:raise ValueError('unstable endpoint')
    if audit is not None:
        index = {id(tag):i for i,tag in enumerate(good)}
        for f in frames:
            tag = f['tag'][0] if len(f['tag'])==1 else None
            if tag is None:
                reason = 'missing_or_multiple'
            elif id(tag) not in index:
                reason = 'id_front_ambiguity_rms_or_size'
            elif not keep[index[id(tag)]]:
                reason = 'translation_MAD_or_rotation'
            else:
                reason = 'kept'
            audit.append(reason)
    return np.median(p[keep],0),rot[keep].mean(),[len(frames),len(tags),int(keep.sum())]

def analyze(root,label):
    import json
    events=[json.loads(l) for l in (root/label/'events.jsonl').open()]
    def event(k):return next(e for e in events if e['event']==k)
    if not any(e['event']=='settled' for e in events):
        raise ValueError('No settled movement; inspect events.jsonl')
    t=event('published')['sent_ns']
    s=event('settled')['mono_ns']
    c=event('dispatch_intent')
    j=int(next(iter(c['command'])))
    target=c['command'][str(j)]
    start=c['measured_start'][j-1]
    src=root/('tagA.jsonl' if label=='A' and (root/'tagA.jsonl').exists() else 'tag.jsonl')
    if label in ('B1','D31','C3') and (root/'tagMotion.jsonl').exists():src=root/'tagMotion.jsonl'
    a=[json.loads(l) for l in src.open() if l.endswith('\n')]
    a=[r for r in a if t-2e9<=r['t']<=s+2e9]
    b=[r for r in a if r['t']<t]
    e=[r for r in a if r['t']>s]
    m=[r for r in a if t<=r['t']<=s]
    print('views',[(len(z),sum(bool(r['tag']) for r in z)) for z in (b,m,e)])
    u,r0,k=endpoint(b)
    v,r1,l=endpoint(e)
    p=np.array([r['raw'] for r in events if r['event']=='matched_feedback'])
    late=np.median(p[p[:,2]>s+500000000,3:],axis=0)
    end=late[j-1]
    print('late',late)
    dt=(p[:,2]-t)/1e9
    y=p[:,j+2]
    mov=(y-start)*np.sign(target-start)
    onset=next(float(dt[i]) for i in range(len(y)-2) if dt[i]>0 and min(mov[i:i+3])>=2)
    gap=max(np.diff([r['t'] for r in a if r['tag']]))/1e6
    z=dict(label=label,j=j,seconds=c['duration'],start=start,target=target,end=end,actual=end-start,error=target-end,ratio=(end-start)/(target-start),tag_mm=(v-u).tolist(),norm_mm=np.linalg.norm(v-u),angle_deg=np.degrees((r1*r0.inv()).magnitude()),frames=[k,l],onset2_s=onset,settled_s=(s-t)/1e9,valid_gap_ms=gap,detect=sum(bool(x['tag']) for x in m)/len(m),late=late.tolist())
    print(z,flush=True)
    (root/label/'metric.json').write_text(json.dumps(z))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    f,ax=plt.subplots(3,1,figsize=(9,7),sharex=True)
    ax[0].plot(dt,y,'.-');ax[0].axhline(target,color='orange');ax[0].set_ylabel('J%d pulse'%j)
    pts=np.array([[ (x['t']-t)/1e9,*((np.array(x['tag'][0]['T_camera_tag'])[:3,3]*1000-u) if x['tag'] else [np.nan]*3)] for x in a])
    ax[1].plot(pts[:,0],pts[:,1:],'.-');ax[1].set_ylabel('Tag XYZ mm')
    ax[2].plot(pts[:,0],np.linalg.norm(pts[:,1:],axis=1),'.-');ax[2].set_ylabel('Tag distance mm');ax[2].set_xlabel('Time since command (s)')
    f.tight_layout();f.savefig(root/label/'trace.png')

if __name__=='__main__':
    import sys
    from pathlib import Path
    analyze(Path(sys.argv[1]),sys.argv[2])
