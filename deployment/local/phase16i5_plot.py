"""Rebuild offline HTML and PNG from anonymized I5 traces."""
from pathlib import Path
import sys
import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from deployment.local.phase16i5_analysis import main, fit


def plot(root,dest):
    rows,traces=main(None,root)
    f=make_subplots(rows=5,cols=2,specs=[[{},{}],[{},{}],[{'type':'scene'},{}],[{},{}],[{},{}]],
        subplot_titles=['Pulse vs target · select in legend','Travel · open = interrupted',
        'J3 → 261 by direction','J3 → 231 · unequal starts','Tag endpoints (mm)',
        'Within-window P95 vs between visits (mm)','J3 positive · descriptive fits',
        'J3 +30 travel · region / duration','Tag coverage & supervision','Host pairing and detection gaps (ms)'],
        vertical_spacing=.065)
    fig,ax=plt.subplots(5,2,figsize=(15,19),layout='constrained')
    def series(i,x,y,name,mode='markers',**kw):
        f.add_trace(go.Scatter(x=x,y=y,name=name,mode=mode,showlegend=i==0,**kw),i//2+1,i%2+1)
        ax.flat[i].plot(x,y,'.-' if 'lines' in mode else '.',label=name)
    for r,t in zip(rows,traces):
        p=np.array(t['pulse'])
        label=r['label']
        x=p[:,2]/1e9
        series(0,x,p[:,r['j']+2],label+' → '+str(r['target']),'lines+markers',legendgroup=label)
        f.add_trace(go.Scatter(x=[0,x[-1]],y=[r['target']]*2,name=label+' goal',line=dict(dash='dot'),
                               showlegend=False,legendgroup=label),1,1)
        ax.flat[0].hlines(r['target'],0,x[-1],linestyles='dotted',alpha=.35)
        name='J%d %s'%(r['j'],label)
        series(1,[abs(r['target']-r['start'])],[abs(r['actual'])],name,
               marker=dict(symbol='circle' if r['valid'] else 'circle-open',size=11,
                           color='#137787' if r['j']==3 else '#c85231'))
    series(1,[20,50],[20,50],'ideal','lines')
    for i,target in enumerate([261,231]):
        g=[r for r in rows if r['target']==target]
        series(2+i,[r['label']+(' +' if r['actual']>0 else ' −') for r in g],
               [r['end'] for r in g],'endpoint')
        for sign in (1,-1):
            group=[r for r in g if r['actual']*sign>0]
            if not group:continue
            p=np.array([r['xyz'] for r in group])
            n=str(target)+(' +' if sign==1 else ' −')
            f.add_trace(go.Scatter3d(x=p[:,0],y=p[:,1],z=p[:,2],text=[r['label'] for r in group],
                        name=n,mode='markers',showlegend=False),3,1)
            ax.flat[4].scatter(p[:,0],p[:,2],label=n)
            series(5,[n]*len(p),[r['noise95'] for r in group],'P95')
            if len(p)>1:
                series(5,[n],[np.sqrt(np.mean(np.sum((p-p.mean(0))**2,axis=1)))],'between RMS',marker=dict(symbol='diamond',size=13))
    x=np.array([30,50])
    y=np.array([next(r['actual'] for r in rows if r['label']==k) for k in ['Direction3','A21']])
    model=fit(x,y)
    series(6,x,y,'complete')
    series(6,x,x-model['b'],'fixed','lines')
    series(6,x,x*model['k'],'ratio','lines')
    series(7,['low 6s','I4 6s','I4 3s','I5 3s'],[22,24,24,y[0]],'actual')
    for i,key in [(8,'detection'),(8,'valid'),(9,'gap_ms'),(9,'paired95_ms')]:
        series(i,[r['label'] for r in rows],[float(r[key]) for r in rows],key)
    for i,a in enumerate(ax.flat):
        a.set_title(f.layout.annotations[i].text if i!=4 else 'Tag X / Z (mm)')
        a.grid(alpha=.25)
        a.tick_params(axis='x',rotation=35)
        if i in (0,4,5,6,8,9):a.legend(fontsize=7,ncol=2)
    fig.savefig(root/'I5.png',dpi=125)
    f.update_layout(height=1850,title='I5 · Pair2, Rep32, J1B2 interrupted · PnP ≠ TCP',template='plotly_white',
                    legend=dict(groupclick='togglegroup'))
    f.write_html(dest/'I5.html',include_plotlyjs=True)


if __name__=='__main__':
    plot(Path(sys.argv[1]),Path(sys.argv[2]))
