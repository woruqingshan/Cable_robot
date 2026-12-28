"""Private I6 run -> numeric evidence and privacy-preserving plots."""
from pathlib import Path
import json, gzip, sys
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial.distance import pdist
from deployment.local.phase16i_analysis import endpoint


def distance_line(points,u,v):
    d=v-u
    if np.linalg.norm(d)<1e-6:
        return None
    a=np.linalg.norm(np.cross(np.asarray(points)-u,d),axis=1)/np.linalg.norm(d)
    return [a.mean(),np.percentile(a,95),a.max()]


def summarize(tr,p,q,g,e):
    start=tr.fk(p)
    def disp(z):
        return (tr.fk(z)-start)[:3,3]*1000
    cmd=(g-start)[:3,3]*1000
    theory,actual=disp(q),disp(e)
    dq=tr.q(q)-tr.q(e)
    sensitivity=[]
    for j in range(5):
        z=q.copy()
        z[j]=e[j]
        sensitivity.append(np.linalg.norm(disp(z)-theory))
    return dict(cmd=cmd,ik=theory,fb=actual,vector_error=actual-cmd,
                base_error_mm=np.linalg.norm(actual-cmd),pulse_error=q-e[:5],
                rad=dq,deg=np.degrees(dq),sensitivity=sensitivity,
                fk_deg=np.degrees(Rotation.from_matrix(start[:3,:3].T@tr.fk(e)[:3,:3]).magnitude()))


def analyze(tr,w,folder,tags,probe):
    ev=[json.loads(l) for l in (folder/'events.jsonl').open()]
    def get(k):
        return next(e for e in ev if e['event']==k)
    t=get('published')['sent_ns']
    s=get('settled')['mono_ns']
    row=get('validated')['plan']
    p,q,g=map(np.array,(row['start'],row['pulse'],row['goal']))
    data=probe[(probe[:,3]>=t-2e9)&(probe[:,3]<=s+3e9)].copy()
    data[:,1]-=data[0,1]
    data[:,:1]-=t
    data[:,2:4]-=t
    a=[dict(t=r['t']-t,tag=[{k:v for k,v in tag.items() if k!='stamp_ns'} for tag in r['tag']])
       for r in tags if t-2e9<=r['t']<=s+2e9]
    b=[r for r in a if r['t']<0]
    z=[r for r in a if r['t']>s-t]
    masks=[[],[]]
    u,R,k=endpoint(b,masks[0])
    v,S,l=endpoint(z,masks[1])
    late=data[(data[:,3]>s-t+5e8)&(data[:,3]<=s-t+1.8e9),4:]
    if len(late)<10:
        raise ValueError('short feedback window')
    e=np.rint(np.median(late,axis=0)).astype(int)
    out=summarize(tr,p,q,g,e)
    m=[r for r in a if 0<=r['t']<=s-t]
    def good(r):
        return len(r['tag'])==1 and r['tag'][0]['front'] and not r['tag'][0]['ambiguous'] and r['tag'][0]['rms_px']<.5 and min(r['tag'][0]['edges_px'])>20 and r['tag'][0]['id']==0
    def xyz(r):
        return np.array(r['tag'][0]['T_camera_tag'])[:3,3]*1000
    gap=max(np.diff([0]+[r['t'] for r in m if good(r)]+[s-t]))/1e6
    points=[xyz(r) for r in m if good(r)]
    line=distance_line(points,u,v) if gap<=200 and len(points)==len(m) and points else None
    noise=np.percentile([np.linalg.norm(xyz(r)-v) for r in z if good(r)],95)
    d=np.array([np.linalg.norm(i) for i in (out['cmd'],out['ik'],out['fb'],v-u)])
    delta=R.inv()*S
    out.update(label=folder.name,start=p,goal=q,end=e,online=get('settled')['actual'],
               start_fk=tr.fk(p),end_fk=tr.fk(e),reference=g,ik_rad=row['target_rad'],
               duration=row['duration_s'],settled_s=(s-t)/1e9,
               complete=any(e['event']=='complete' for e in ev),tag=v-u,tag0=u,tag1=v,
               R0=R.as_matrix(),R1=S.as_matrix(),tag_deg=np.degrees(delta.magnitude()),
               lengths=d,errors=d[1:]-d[0],absolute=abs(d[3]-d[0]),ratio=d[3]/d[0],
               noise95=noise,frames=[k,l],line=line,gap_ms=gap)
    rel=lambda y:(tr.fk(y)-tr.fk(p))[:3,3]*1000
    trace=dict(pulse=data,frames=a,masks=masks,tagpath=np.array(points)-u,
               fk=[rel(z[4:]) for z in data],
               planned=[rel(y) for y in np.rint(np.linspace(p[:5],q,51)).astype(int)])
    out['gap_count']=int(sum(np.diff(data[:,1])!=1))
    out['j5range']=[data[:,8].min(),data[:,8].max()]
    out['ik_error_m_rad']=row['ik_error']
    out['rounded_error_m_rad']=row['rounded_error']
    out['target_fk']=row['rounded_fk']
    out['joint_table']=[dict(joint=i+1,start=p[i],target=q[i],actual=e[i],
                             desired=q[i]-p[i],travel=e[i]-p[i],error=q[i]-e[i],
                             absolute=abs(q[i]-e[i]),rad=out['rad'][i],deg=out['deg'][i])
                        for i in range(5)]
    out['dynamic_count']=[len(points),len(m)]
    out['offset_mm']=row['offset_mm']
    out['safety_events']=[dict(event=x['event'],ns=x['mono_ns']-t,detail=x.get('detail'))
                           for x in ev if x['event'] in ('failure','stop_requested','complete','settled','published')]
    out['times_ns']=[min((r for r,status in zip(window,mask) if status=='kept'),key=lambda r:np.linalg.norm(xyz(r)-pos))['t']+t
                     for window,pos,mask in [(b,u,masks[0]),(z,v,masks[1])]]+[t]
    return out,trace


def repeat(rows):
    pts=np.array([r['tag1'] for r in rows])
    rr=Rotation.from_matrix([r['R1'] for r in rows])
    return dict(mean=pts.mean(0),sd=pts.std(0,ddof=1),
                rms=np.sqrt(np.mean(np.sum((pts-pts.mean(0))**2,axis=1))),
                max_pair=max(pdist(pts)),drift=pts[-1]-pts[0],
                angles=np.degrees((rr.mean().inv()*rr).magnitude()))


def encode(a):
    return a.tolist()


def run(w,o):
    import deployment.local.phase17 as h
    h.setup()
    tags=[json.loads(l) for l in (w/'tag.jsonl').open() if l.endswith('\n')]
    probe=np.array([json.loads(l) for l in (w/'probe').open() if l.endswith('\n')])
    rows={}
    traces={}
    images={}
    for log in sorted(w.glob('*/events.jsonl'),key=lambda x:x.stat().st_mtime):
        if '"event": "settled"' not in log.read_text():
            continue
        name=log.parent.name
        r,trace=analyze(h.tr,w,log.parent,tags,probe)
        images[name]=r.pop('times_ns')
        rows[name]=r
        traces[name]=trace
        print(name,np.round(r['lengths'],2),r['end'],round(r['tag_deg'],2),
              round(r['noise95'],2),round(r['gap_ms']),np.round(r['sensitivity'],2))
    rep=repeat([rows[n] for n in ['First','B2','B3']])
    ret={j:np.linalg.norm(rows[j]['tag1']-rows[i]['tag0']) for i,j in
         [('First','Return1'),('Twenty','Return2'),('B2','Return3'),('Thirty','RThirty')]
         if j in rows}
    print(rep,ret)
    (w/'images.json').write_text(json.dumps(images))
    (o/'metrics.json').write_text(json.dumps(dict(rows=rows,repeat=rep,returns=ret),default=encode,indent=2))
    with gzip.open(o/'traces.json.gz','wt') as f:
        json.dump(traces,f,default=encode)


if __name__=='__main__':
    run(*map(Path,sys.argv[1:]))

