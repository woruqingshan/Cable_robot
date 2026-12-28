"""Build offline dashboards. Include site images only in private output."""
from pathlib import Path
import base64, json, gzip, sys
import numpy as np
from plotly.subplots import make_subplots
import plotly.graph_objects as go


def build(o,w):
    data=json.loads((o/'metrics.json').read_text())
    rows=data['rows']
    traces=json.load(gzip.open(o/'traces.json.gz'))
    imgs=json.loads((w/'images.json').read_text()) if w else {}
    html=['<!DOCTYPE html><meta charset=utf-8><style>body{font:16px system-ui;max-width:1200px;margin:auto}img{width:49%}nav{position:sticky;top:0;background:white;padding:15px;z-index:9}a{margin:6px}</style><h1>I6 · 笛卡尔位移</h1><p>基座 FK 和相机 Tag 独立显示。虚拟关节插值仅为名义路径。Return1 和 Down 为保护中断后的诊断数据（图表含这两段）。Tag 中心未做 TCP 标定。</p>']
    html.append('<nav>'+''.join(f'<a href="#{k}">{k}</a>' for k in rows)+'</nav>')
    f=make_subplots(rows=2,cols=2,specs=[[{},{}],[{'type':'scene'},{}]],
        subplot_titles=['独立目标 · mm','姿态变化 · °','固定 B 端点 · 相机 mm','返回残差 · mm'])
    keys=[n for n in ('Five','First','Twenty','Thirty','Back','Up','Down') if n in rows]
    for i,name in enumerate(['指令','量化','反馈','Tag']):
        f.add_bar(x=keys,y=[rows[k]['lengths'][i] for k in keys],name=name,row=1,col=1)
    for name in ('fk_deg','tag_deg'):
        f.add_bar(x=list(rows),y=[v[name] for v in rows.values()],name=name,row=1,col=2)
    x,y,z=np.array([rows[k]['tag1'] for k in ['First','B2','B3']]).T
    f.add_trace(go.Scatter3d(x=x,y=y,z=z,text=['First','B2','B3'],mode='markers+text'),2,1)
    f.add_bar(x=list(data['returns']),y=list(data['returns'].values()),name='返回',row=2,col=2)
    f.update_layout(height=740)
    html.append(f.to_html(full_html=False,include_plotlyjs=True))
    for n,r in rows.items():
        a=traces[n]
        html.append(f'<h2 id="{n}">{n} · {r["duration"]} s</h2><p>目标向量 {np.round(r["cmd"],2)} mm · 指令 / 量化 / FK / Tag {np.round(r["lengths"],2)} mm · Tag 姿态 {r["tag_deg"]:.2f}° · 完整监督 {r["complete"]}</p>')
        if w:
            import cv2
            for t,mask in zip(imgs[n],a['masks']):
                im=cv2.imread(str(w/f'{t}.png'))
                if im is None:
                    raise ValueError(f'No exact private frame {t}')
                frame=next(x for x in a['frames'] if x['t']==t-imgs[n][2])
                pts=np.rint(frame['tag'][0]['corners']).astype('int32')
                cv2.polylines(im,[pts],True,(0,250,120),1)
                cv2.putText(im,'ID 0',tuple(pts[0]),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,250,120),1)
                html.append('<img src="data:image/jpeg;base64,'+base64.b64encode(cv2.imencode('.jpg',im)[1]).decode()+'">')
        f=make_subplots(rows=2,cols=2,specs=[[{'type':'scene'},{'type':'scene'}],[{},{}]],
                   subplot_titles=['base_link · mm','环境相机 Tag · mm','五轴实际与目标 · Pulse','单关节替换影响 · mm'])
        for key,col in [('planned',1),('fk',1),('tagpath',2)]:
            x,y,z=np.array(a[key]).T
            f.add_trace(go.Scatter3d(x=x,y=y,z=z,name=key,mode='markers' if col==2 else 'lines+markers',
                       marker=dict(size=2)),1,col)
        p=np.array(a['pulse'])
        for i in range(5):
            f.add_scatter(x=p[:,3]/1e9,y=p[:,4+i],name=f'J{i+1}',row=2,col=1)
            f.add_scatter(x=[0,r['settled_s']],y=[r['goal'][i]]*2,line=dict(dash='dot'),name=f'J{i+1} target',row=2,col=1)
        f.add_bar(x=['J1','J2','J3','J4','J5'],y=r['sensitivity'],name='敏感性',row=2,col=2)
        f.update_layout(height=810,scene=dict(aspectmode='data'),scene2=dict(aspectmode='data'))
        html.append(f.to_html(full_html=False,include_plotlyjs=False))
    ((w or o)/'I6.html').write_text('\n'.join(html))


if __name__=='__main__':
    build(Path(sys.argv[1]),Path(sys.argv[2]) if len(sys.argv)>2 else None)

