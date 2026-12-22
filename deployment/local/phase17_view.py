"""Plots and self-contained interactive scene from Phase 1.7-A results."""
import json
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
import plotly.graph_objects as go
import plotly.io as pio
from .phase17 import D


def read(name):
    return json.loads((D/name).read_text())


def maps(data, winners):
    fig,axes=plt.subplots(2,3,figsize=(14,9),layout='constrained',facecolor='#f7fafc')
    fig.suptitle('RJ45   /   Horizontal approach     •     Y = 0 mm     /     10 mm grid',
                 fontweight='bold',fontsize=17)
    plane=data[data[:,1]==0]
    x,z=np.unique(plane[:,0]),np.unique(plane[:,2])
    for ax,col,title in zip(axes.flat,[3,4,5,6,7,8],[
            '01   Position only','02   Horizontal face pose','03   Approach + withdrawal',
            '04   Rounded pulse path','05   Min joint margin  /  deg','06   TCP sensitivity  /  mm RSS']):
        values=plane[:,col].reshape(len(x),len(z)).T
        ax.set_facecolor('#e1e8ee')
        cm=ListedColormap(['#e1e8ee','#007f79']) if col<7 else ('viridis' if col==7 else 'magma')
        artist=ax.imshow(values,extent=(x.min()-5,x.max()+5,z.min()-5,z.max()+5),
                         origin='lower',interpolation='nearest',cmap=cm)
        if col>=7:
            fig.colorbar(artist,ax=ax,shrink=.7)
        if col>=6:
            ax.scatter(*winners[0]['port'][::2],marker='*',s=155,c='#ffcc49',edgecolors='black')
        ax.set_title(title,loc='left',fontweight='bold',fontsize=11)
        ax.set_xlabel('Forward from J1  /  mm')
        ax.set_ylabel('Above J2  /  mm')
    fig.savefig(D/'maps.png',dpi=160)
    plt.close(fig)


def cone(origin,R,cam,depth):
    K=np.array(cam['k']).reshape(3,3)
    corners=np.array([[u,v,1] for u,v in ((0,0),(0,cam['h']),(cam['w'],cam['h']),(cam['w'],0))])
    corners=origin+depth*(corners@np.linalg.inv(K).T)@np.array(R).T
    return [v for i in range(4) for v in (origin,corners[i],corners[(i+1)%4])]


def draw(w,i):
    f=w['frames'][i]
    env=w['env']
    port=np.array(w['port'])
    table=port[2]-w['table_height']
    traces=[]
    def line(name,xyz,color,width=5,mode='lines',opacity=1):
        x,y,z=np.array(xyz).T
        traces.append(go.Scatter3d(x=x,y=y,z=z,name=name,mode=mode,
                      opacity=opacity,line=dict(color=color,width=width),
                      marker=dict(size=4,color=color),
                      hovertemplate='%{x:.1f}, %{y:.1f}, %{z:.1f} mm<extra>'+name+'</extra>'))
    def box(name,a,b,color):
        x,y,z=np.array([[i,j,k] for i in (a[0],b[0]) for j in (a[1],b[1])
                                 for k in (a[2],b[2])]).T
        traces.append(go.Mesh3d(x=x,y=y,z=z,alphahull=0,color=color,opacity=.23,
                                name=name,showlegend=True,hoverinfo='name'))
    line('Arm',f['chain'],'#16455e',13,'lines+markers')
    line('Assumed plug',[f['chain'][-1],f['tip']],'#cf5236',9,'lines+markers')
    line('Path',[a['tip'] for a in w['frames']],'#ef9527',6)
    line('Port',[port],'#ae1738',mode='markers')
    line('D405 mount',[f['chain'][3],f['eye']],'#198961',6,'lines+markers')
    line('Wrist FOV',cone(f['eye'],f['R'],cameras['wrist'],155),'#1b966b',3,opacity=.65)
    line('Environment FOV',cone(env['eye'],env['R'],cameras['env'],env['distance']),'#7454bd',2,opacity=.48)
    line('Camera aim',[env['eye'],env['aim']],'#7454bd',4,'lines+markers')
    line('Tag proxy',[f['eye'],np.array(f['eye'])+[0,0,cfg['tag_above_camera']]],'#c58212',5,'lines+markers')
    box('Table',[-200,-260,table-6],[420,260,table],'#778893')
    box('Chassis proxy',[-140,-cfg['chassis_half_width'],table],
        [cfg['chassis_front_from_J1'],cfg['chassis_half_width'],cfg['chassis_top_relative_J2']],'#20725d')
    b,h=cfg['panel_half_width'],cfg['panel_half_height']
    box('Panel proxy',port+[0,-b,-h],port+[20,b,h],'#d07353')
    return traces

def render():
    global cfg,cameras
    cfg=read('config.json')
    cameras=read('cameras.json')
    winners=read('layouts.json')['layouts']+[read('lower.json')]
    data=np.loadtxt(D/'coarse.csv',delimiter=',',skiprows=1)
    maps(data,winners)
    layers=[]
    for j,w in enumerate(winners):
        layers.append([json.loads(pio.to_json(go.Figure(draw(w,i))))['data']
                       for i in range(len(w['frames']))])
    fig=go.Figure(layers[0][0])
    for name,key,color in [('Position only',3,'#648396'),('Face pose',4,'#9d6ca1'),
                           ('Path',5,'#009586'),('Rounded',6,'#f08926')]:
        mask=data[:,key]==1
        if key<6:
            mask &= data[:,key+1]==0
        x,y,z=data[mask,:3].T
        fig.add_scatter3d(x=x,y=y,z=z,name=name,mode='markers',visible='legendonly',
                          marker=dict(size=2,color=color,opacity=.34))
    fig.update_layout(scene=dict(aspectmode='data',xaxis_title='X from J1 / mm',
                      yaxis_title='Y / mm',zaxis_title='Z from J2 / mm',
                      camera=dict(eye=dict(x=1.15,y=-1.65,z=.8)),uirevision='keep'),
                      font=dict(family='Arial',color='#123048'),margin=dict(t=0,r=0,l=0,b=0),
                      legend=dict(font_size=11),paper_bgcolor='#f5f8fa')
    controls="""<!doctype html><meta charset=utf-8><title>JetRover · RJ45</title>
<style>body{font:16px system-ui;background:#f5f8fa;color:#173a4c;margin:2% 4%}
small{color:#97601e}select,input{accent-color:#008376;margin:8px;padding:6px}
#stats{background:white;padding:14px;border-left:4px solid #008376}
#chart{height:67vh;min-height:460px}</style>
<h2>JetRover　/　水平插拔工作空间　<small>离线几何假设 · 未验收接触</small></h2>
布局 <select id="pick"></select>　前进 / 退出 <input id="step" type="range" min="0" value="0">
<span id="distance"></span><div id="stats"></div><div id="chart"></div>
拖动旋转，滚轮缩放。点击图例切换视锥和粗网格。原点位于 J2 轴心，单位 mm。
紫色为环境相机，绿色为腕部相机。视锥按针孔绘制，不含遮挡。高度根据 URDF 推算。
<script>"""
    script="""
const pick=document.getElementById('pick'), step=document.getElementById('step')
W.forEach((w,j)=>pick.add(new Option((j===5?'低位备选':'方案 '+(j+1))+' · '+w.port.join(' / '),j)))
function update(){
 let j=+pick.value,w=W[j],i=+step.value
 step.max=w.offsets.length-1
 document.getElementById('distance').textContent='距面板 '+w.offsets[i]+' mm'
 document.getElementById('stats').textContent='网口离桌 '+w.table_height.toFixed(1)+' mm　|　最小余量 '+w.margin_deg.toFixed(1)+'°　|　Pulse '+w.pulse[i].join(' / ')+'　|　腕部网口投影 '+w.frames[i].port_uv.map(Math.round).join(', ')+' px'
 let traces=layers[j][i]
 Plotly.restyle('chart',Object.fromEntries(['x','y','z'].map(k=>[k,traces.map(t=>t[k])])),traces.map((_,i)=>i))
}
step.oninput=pick.onchange=update
Plotly.newPlot('chart',fig.data,fig.layout,{responsive:true,displaylogo:false}).then(update)
</script>"""
    from plotly.offline import get_plotlyjs
    page=controls+get_plotlyjs()+'\n</script><script>const layers='+json.dumps(layers,separators=(',',':'))
    page+=',W='+json.dumps(winners)+',fig='+pio.to_json(fig)+script
    (D/'scene.html').write_text(page)


if __name__=='__main__':
    render()
