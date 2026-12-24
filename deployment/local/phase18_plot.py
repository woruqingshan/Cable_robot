"""Self-contained Plotly diagnostics from sanitized experiment outputs."""
import json, sys
from pathlib import Path
import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

root=Path(sys.argv[1])
runs=json.loads((root/'response.json').read_text())
live=[x for x in json.loads((root/'live.json').read_text()) if 'obs' in x]
fig=make_subplots(rows=4,cols=2,specs=[[{},{}],[{},dict(type='scene')],
    [dict(type='scene'),{}],[{},{}]],vertical_spacing=.07,
    subplot_titles=['XYZ · controller units','Rotation · controller units',
    'Gripper · positive closes','Decoded cumulative increments · mm',
    'Language · seed 7 · mm','Vision vs V0 · L2','State vs V0 · L2','Latency · ms (log)'])
colors=['#007f86','#d95438','#5156b1']
for seed,run in runs.items():
    for key,v in run.items():
        a=np.array(v['a'])
        for j in range(7):
            fig.add_trace(go.Scatter(x=list(range(1,11)),y=a[:,j],name=['X','Y','Z','Rx','Ry','Rz','grip'][j],
                line_color=colors[j%3],visible=False,showlegend=False),1+j//6,1+(j//3)%2)
        def path():
            return go.Scatter3d(**dict(zip('xyz',np.vstack([[0,0,0],v['xyz_mm']]).T)),
                mode='lines+markers',marker_size=3,name=key, text=v['prompt'],visible=False,showlegend=False)
        fig.add_trace(path(),2,2)
groups=len(fig.data)//8
for k,v in runs['7'].items():
    if k.startswith('P'):
        t=path()
        t.update(visible=True,showlegend=True)
        fig.add_trace(t,3,1)
for row,prefix,n in [(3,'V',7),(4,'S',5)]:
    keys=[prefix+str(i) for i in range(n)]
    z=[[r[k]['l2'] for k in keys] for r in runs.values()]
    fig.add_trace(go.Heatmap(x=keys,y=['seed '+s for s in runs],z=z,texttemplate='%{z:.3f}',
        zmin=0,zmax=max(.001,float(np.max(z))),colorscale='Teal',showscale=False),row,2 if row==3 else 1)
for key in ['gpu','server','rtt','e2e']:
    fig.add_trace(go.Scatter(y=[1000*(x if key in x else x['record'])[key] for x in live],
        mode='lines+markers',name=key),4,2)
fig.update_yaxes(type='log',row=4,col=2)
buttons=[]
for i,(s,k) in enumerate((s,k) for s,r in runs.items() for k in r):
    vis=[j//8==i for j in range(groups*8)]
    buttons.append(dict(label=s+' / '+k,method='restyle',args=[{'visible':vis},list(range(groups*8))]))
for t in fig.data[:8]:
    t.visible=True
fig.update_layout(template='plotly_white',height=1540,margin=dict(t=156),title='π₀.₅-LIBERO   /   Offline response   ·   No robot execution',
    updatemenus=[dict(buttons=buttons,x=0,y=1.066,xanchor='left')])
fig.update_scenes(aspectmode='data')
html=fig.to_html(include_plotlyjs=True,div_id='responses')
note='<div style="font:15px system-ui;padding:16px;background:#eff7fa">选择种子和条件查看前四图。XYZ / RxRyRz 依次为绿、橙、紫。三维图基于源控制器假设，非实际位移。<br>'
note+=' · '.join(k+' '+v['prompt'] for k,v in runs['7'].items() if k.startswith('P'))
note+='<br>V0 双图 / V1 黑环境 / V2 黑腕 / V3 全黑 / V4 换环境 / V5 换腕 / V6 复制腕。S0 零 / S1 FK / S2 位置 / S3 姿态 / S4 夹爪。</div>'
(root/'response.html').write_text(html.replace('<body>','<body>'+note))
