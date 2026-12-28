"""Offline audit. Private run is read-only. Export only reviewed numeric fields."""
import csv
import json
from pathlib import Path
import numpy as np
from deployment.local.phase1_supervised import digest, require
from deployment.local.phase16i6 import endpoint
from deployment.local.phase16i6_analysis import analyze, encode

def audit(tr, root, archive, out):
    tags=[json.loads(l) for l in (root/'tag.jsonl').open() if l.endswith('\n')]
    probe=np.array([json.loads(l) for l in (root/'probe').open() if l.endswith('\n')])
    versions=json.loads((archive/'versions.json').read_text())
    records={}
    with (archive/'summary.csv').open() as f:
        summary=list(csv.DictReader(f))
    for s in summary:
        n=s['segment']
        events=[json.loads(l) for l in (root/n/'events.jsonl').open()]
        def event(k):
            row,=[e for e in events if e['event']==k]
            return row
        req=json.loads((root/(n+'.json')).read_text())
        plan=json.loads((root/(n+'-pre')/'plan.json').read_text())
        approval=event('approved')
        require(digest(plan)==approval['plan_sha'] and req==approval['request']==plan['request'],n+' approval')
        version=versions[n+'-pre']
        for key,h in version['source'].items():
            require(h==event('identity')['source'][key]==plan['identity']['source'][key],n+' '+key)
        r,a=analyze(tr,root,root/n,tags,probe)
        p=r['start']
        solved=endpoint(tr,p,req['strokes'][n],req['region'])
        require(np.allclose(solved['goal'],r['reference']) and solved['pulse']==r['goal'].tolist(),n+' IK')
        intent=event('dispatch_intent')
        cmd={str(i):int(x) for i,x in enumerate(r['goal'],1) if x!=p[i-1]}
        require(intent['command']==cmd and intent['measured_start']==p.tolist(),n+' dispatch')
        for k in ['echo','forwarded']:
            msg=event(k)
            require({str(j):v for j,v in msg['positions']}==cmd and msg['duration']==r['duration'],n+' '+k)
        z=tr.ik.tcp(np.asarray(solved['target_rad']))
        norm=np.linalg.norm
        mm=lambda x,y:float(norm((np.array(x)-y)[:3,3])*1000)
        rec=dict(request=req,plan_sha=approval['plan_sha'],continuous_fk=z,
                 ik_error_mm=mm(z,r['reference']),rounding_mm=mm(r['target_fk'],z),
                 tracking_mm=mm(r['end_fk'],r['target_fk']),tag_mm=r['lengths'][3],
                 tag_deg=r['tag_deg'],complete=r['complete'],late=r['end'],lengths=r['lengths'])
        for key,val in zip(('command_mm','quantized_fk_mm','feedback_fk_mm','tag_mm','tag_minus_command_mm',
                           'tag_completion_pct','tag_rotation_deg','fk_vector_error_mm','tag_endpoint_p95_mm',
                           'max_valid_gap_ms','settled_s','duration_s','valid_dynamic_frames','total_dynamic_frames'),
                          [*r['lengths'],r['errors'][2],r['ratio']*100,r['tag_deg'],r['base_error_mm'],
                           r['noise95'],r['gap_ms'],r['settled_s'],r['duration'],*r['dynamic_count']]):
            tol={'max_valid_gap_ms':.5,'tag_completion_pct':.05}.get(key,.005)
            if abs(float(s[key])-val)>tol+1e-8:print(n,key,s[key],val)
        for key,v in zip(('start','target','late'),(p,r['goal'],r['end'])):
            require(list(map(int,s[key+'_pulses_1_to_5'].split()))==list(v[:5]),n+' pulses')
        for key,v in [('feedback_fk_xyz_mm',r['fb']),('tag_camera_xyz_mm',r['tag'])]:
            require(np.allclose(np.fromstring(s[key],sep=' '),v,atol=.005),n+' vector')
        require(r['complete']==(s['supervision']=='complete') and not r['gap_count'],n+' status')
        if not r['complete']:
            raw=[e['raw'] for e in events if e['event']=='matched_feedback'][-1]
            idx,=np.flatnonzero(probe[:,1]==raw[0])
            require(probe[idx,1:].tolist()==raw,n+' probe mismatch')
            j=int(np.argmax(abs(np.array(raw[3:])-r['online'])))
            t=event('settled')['mono_ns']
            frames=[f for f in tags if abs(f['t']-raw[2])<=150e6 and len(f['tag'])==1]
            rec['incident']=dict(axis=j+1,reference=r['online'][j],failure_ms=(event('failure')['mono_ns']-t)/1e6,
                probe_ms_pulse=[[(x[3]-t)/1e6,x[4+j]] for x in probe[idx-1:idx+2]],
                tag_ms_xyz=[[(f['t']-t)/1e6,*np.multiply(np.array(f['tag'][0]['T_camera_tag'])[:3,3],1000)] for f in frames])
            print(n,rec['incident']['probe_ms_pulse'],len(frames))
        records[n]=rec
    require(len(records)==13,'missing segment')
    out.write_text(json.dumps(records,default=encode,allow_nan=False,indent=2)+'\n')

def dashboard(out, private):
    """Add replay comparisons to a fresh private copy of the original dashboard."""
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots
    from deployment.local.phase16i6_plot import build
    records=json.loads((out/'audit.json').read_text())
    build(out,private)
    f=make_subplots(rows=2,cols=2,subplot_titles=[
        '各阶段位置偏差 · mm（不可相加）','正反向单样本 · mm',
        'Return1 · J2 判稳后','Down · J4 判稳后'])
    for field in ('ik_error_mm','rounding_mm','tracking_mm'):
        f.add_bar(x=list(records),y=[v[field] for v in records.values()],name=field,row=1,col=1)
    for i,key in enumerate(('指令','量化 FK','反馈 FK','Tag')):
        f.add_bar(x=['+X','−X'],y=[records[n]['lengths'][i] for n in ('First','Back')],name=key,row=1,col=2)
    for col,n in enumerate(('Return1','Down'),1):
        a=records[n]['incident']
        x,y=zip(*a['probe_ms_pulse'])
        f.add_scatter(x=x,y=y,name=n,mode='lines+markers',row=2,col=col)
        f.add_vline(x=a['failure_ms'],line_dash='dot',row=2,col=col)
        f.update_xaxes(title_text='判稳后 ms · 虚线为保护事件',row=2,col=col)
        f.update_yaxes(title_text='Pulse',row=2,col=col)
    f.update_layout(height=710)
    page=private/'I6.html'
    extra='<h2>离线复核</h2><p>两次中断仅供诊断。程序和独立记录器读取同一反馈源，不能据此判定机械跳动。固定目标的请求长度随实际起点变化。</p>'
    page.write_text(page.read_text().replace('<h2 id="First">',extra+f.to_html(full_html=False,include_plotlyjs=False)+'<h2 id="First">',1))


if __name__=='__main__':
    import sys
    from deployment.local.analyze_phase12_drift import rig
    audit(rig(),*map(Path,sys.argv[1:]))
