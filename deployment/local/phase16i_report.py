"""Private interactive report and anonymous relative-time traces."""
import json,sys,gzip,base64
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from deployment.local.phase16i_analysis import endpoint
from deployment.local.analyze_phase12_drift import rig
from deployment.local.phase16g2_geometry import links
from plotly.subplots import make_subplots
import plotly.graph_objects as go

def report(root,out):
    tr=rig()
    page=['<meta charset=utf-8><title>JetRover I4</title><style>body{font:16px system-ui;margin:3%}img{width:43%}section{border-top:2px solid #1e7386}</style><h1>JetRover · Tag 24 mm</h1>RGB · 真实反馈 · 名义末端 FK · 独立 Tag，未测 TCP']
    metrics=[]
    samples=[]
    for name in ('A','B1','D31','C3'):
        ev=list(map(json.loads,(root/name/'events.jsonl').open()))
        def one(k):return next(e for e in ev if e['event']==k)
        m=json.loads((root/name/'metric.json').read_text())
        t=one('published')['sent_ns']
        s=one('settled')['mono_ns']
        path=root/('tagA.jsonl' if name=='A' else 'tagMotion.jsonl' if (root/'tagMotion.jsonl').exists() else 'tag.jsonl')
        a=[x for x in (json.loads(l) for l in path.open() if l.endswith('\n')) if t-2e9<=x['t']<=s+2e9]
        p=np.array([r['raw'] for r in ev if r['event']=='matched_feedback'])
        dt=(p[:,2]-t)/1e9
        y=p[:,m['j']+2]
        pts=[]
        for suffix,frames in [('start',[r for r in a if r['t']<t]),('end',[r for r in a if r['t']>s])]:
            u,R,k=endpoint(frames)
            pts.append(u)
            if suffix=='start':R0=R
            choices=[r for r in frames if r['tag'] and (root/(str(r['t'])+'.png')).exists()]
            nearest=min(choices,key=lambda r:np.linalg.norm(np.array(r['tag'][0]['T_camera_tag'])[:3,3]*1000-u))
            img=(root/(str(nearest['t'])+'.png')).read_bytes()
            page.append('<img alt="'+name+suffix+'" src="data:image/png;base64,'+base64.b64encode(img).decode()+'">')
            pair=[p[np.argmin(abs(p[:,2]-r['t']))] for r in frames]
            pair=[v[3:] for r,v in zip(frames,pair) if abs(r['t']-v[2])<100000000]
            if len(pair)>=5:
                q=np.median(pair,axis=0).round().astype(int)
                L=links(tr,q)
                def T(rot,pos):
                    M=np.eye(4);M[:3,:3]=rot;M[:3,3]=pos/1000
                    return M.tolist()
                samples.append(dict(id=name+suffix,split='MOTION_EVALUATION',pulse=q.tolist(),
                    robot=T(L['R4'],L['link4']),tag=T(R.as_matrix(),u),pairs=len(pair)))
        x=np.array([(r['t']-t)/1e9 for r in a])
        xyz=[];angle=[];reason=[]
        for r in a:
            g=r['tag'][0] if r['tag'] else None
            why='lost' if not g else 'pose' if g['ambiguous'] or not g['front'] or g['rms_px']>=.5 else 'ok'
            reason.append(why)
            T=np.array(g['T_camera_tag']) if g else None
            xyz.append(T[:3,3]*1000-pts[0] if g else [np.nan]*3)
            angle.append(np.degrees((Rotation.from_matrix(T[:3,:3])*R0.inv()).magnitude()) if g else None)
        xyz=np.array(xyz)
        fk=lambda v:tr.fk(np.array(v))[:3,3]*1000
        start=one('dispatch_intent')['measured_start']
        goal=start.copy();goal[m['j']-1]=m['target']
        dist=lambda v:float(np.linalg.norm(fk(v)-fk(start)))
        moving=(dt>=m['onset2_s'])&(dt<=m['seconds'])
        m.update(fk_goal=dist(goal),fk_end=dist(np.rint(m['late']).astype(int)),slope=float(np.polyfit(dt[moving],y[moving],1)[0]),
            full_start=start,raw_end=one('settled')['actual'],max_pair_ms=max(min(abs(dt-i)) for i in x if 0<i<(s-t)/1e9)*1000,
            depth_count=sum(bool(r['tag']) and r['tag'][0]['depth_residual_mm'] is not None for r in a),
            first_change=float(dt[(dt>0)&(y!=m['start'])][0]),controller_echo=[one(k)['positions'] for k in ['echo','forwarded']])
        metrics.append(m)
        print(name,m['fk_goal'],m['fk_end'],m['slope'],m['depth_count'],m['max_pair_ms'])
        fig=make_subplots(rows=4,cols=2,specs=[[{},{}],[{},{}],[{},{}],[{'type':'scene'},{}]],subplot_titles=['Pulse','Six axes','Tag ΔXYZ (mm)','Angle °','Distance (different anchors)','Frame intervals (ms)','Tag in camera frame','Time pairing (ms)'])
        def add(t,v,title,row,col):fig.add_trace(go.Scatter(x=t,y=v,name=title),row,col)
        add(dt,y,'raw',1,1);add(dt,np.full(len(dt),m['target']),'goal',1,1)
        est=[]
        for i in range(len(dt)):est.append(np.median(p[max(0,i-4):i+1,3:],0))
        add(dt,np.array(est)[:,m['j']-1],'rolling median',1,1)
        for j in range(6):add(dt,p[:,j+3],'ID'+str([1,2,3,4,5,10][j]),1,2)
        for j in range(3):
            add(x,xyz[:,j],'XYZ'[j],2,1)
            add(x,[np.nanmedian(xyz[max(i-2,0):i+3,j]) for i in range(len(x))],'offline median '+'XYZ'[j],2,1)
        add(x,angle,'Tag',2,2);add(dt,[dist(v[3:]) for v in p],'nominal EE',3,1)
        add(x,np.linalg.norm(xyz,axis=1),'Tag mm',3,1);add(x[1:],np.diff(x)*1000,'frame',3,2)
        add(x,[min(abs(dt-i))*1000 if 0<i<(s-t)/1e9 else None for i in x],'nearest pulse',4,2)
        fig.add_trace(go.Scatter3d(x=xyz[:,0],y=xyz[:,1],z=xyz[:,2],name='Tag'),4,1)
        fig.update_layout(height=1050,title=name+' · J'+str(m['j']))
        page.append(fig.to_html(full_html=False,include_plotlyjs=name=='A'))
        with gzip.open(out/(name+'.json.gz'),'wt') as f:
            json.dump(dict(t=dt.tolist(),pulse=p[:,3:].tolist(),median5=np.array(est).tolist(),frame=x.tolist(),tag=[r['tag'] for r in a],reason=reason),f,default=lambda a:a.tolist())
    (root/'I4.html').write_text(''.join(page))
    (out/'metrics.json').write_text(json.dumps(metrics,indent=1))
    (out/'samples.json').write_text(json.dumps(samples,indent=1))

if __name__=='__main__':report(*map(Path,sys.argv[1:]))
