"""Standalone vector panels; no plotting dependencies."""
import csv
from .common import OUT,np,pilot
from .splits import gain

def render():
    rows=list(csv.DictReader((OUT/'splits/metrics.csv').open()))
    two=[r for r in rows if r['size']=='2']
    svg=['<svg xmlns="http://www.w3.org/2000/svg" width="1120" height="780" viewBox="0 0 1120 780">',
         '<rect width="1120" height="780" fill="#f1f5f9"/><g font-family="Arial,sans-serif" fill="#14364d">']
    def box(x,y,w,h,c):
        svg.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" fill="{c}"/>')
    def label(x,y,t,size=13):
        svg.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}">{t}</text>')
    def dot(x,y):
        svg.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="4" opacity=".55" fill="#007a73"/>')
    def line(pts):
        svg.append('<polyline fill="none" stroke="#077c77" stroke-width="2" points="'+' '.join(f'{x:.1f},{y:.1f}' for x,y in pts)+'"/>')
    label(25,35,'M4   /   50 starts · 9 archived sequences · overlapping splits',23)
    for i,t in enumerate(['Spearman · two probes','Mean rho · defined splits','Pair rho · red negative, grey NA',
                          'Original split · probe vs holdout H','Holdout H · median split','Top-k gain · mean steps vs random']):
        x=20+i%3*367
        y=60+350*(i//3)
        box(x,y,350,328,'white')
        label(x+15,y+29,t,16)
    def whiskers(x,v,f):
        a,b,c,d,e=map(f,np.percentile(v,[0,25,50,75,100]))
        box(x,e,2,a-e,'#163b52')
        box(x-17,d,36,b-d,'#84cfc5')
        box(x-17,c,36,2,'#163b52')
    for t in [-1,0,1]:
        label(32,226-t*105,t)
        box(55,222-t*105,300,1,'#dce6ed')
    pts=[]
    for i in range(1,5):
        x=20+75*i
        whiskers(x,[float(r[f'r{i}']) for r in two if r[f'r{i}']],lambda v:222-105*v)
        label(x-9,360,f'M{i}')
        v=[float(r['r4']) for r in rows if int(r['size'])==i and r['r4']]
        y=330-215*np.mean(v)
        pts.append((x+375,y))
        dot(x+375,y)
        label(x+355,y-13,f'{np.mean(v):.3f}')
        label(x+345,355,f'{i} ({len(v)})')
    line(pts)
    label(410,378,'Probe count (defined splits)')
    for i in range(9):
        label(808+30*i,112,i+1)
        label(783,135+i*27,i+1)
    for r in two:
        i,j=[int(t)-1 for t in r['probe'].split('.')]
        v=float(r["r4"] or 0)
        x,y=797+j*30,119+i*27
        box(x,y,29,26,'#e0e5ec' if not r['r4'] else '#feb9a9' if v<0 else f'rgb({240-int(125*v)},220,204)')
        label(x+1,y+16,f'{v:.2f}'.replace('0.','.') if r['r4'] else 'NA',11)
    h=np.array([r['H'] for r in pilot()])
    a,b=h[:,:2].mean(1),h[:,2:].mean(1)
    for t in (0,5,10):
        label(35,702-t*23,t)
        label(54+28*t,722,t)
        label(405,702-t*23,t)
        for x in (58,430):
            box(x,698-t*23,280,1,'#dce6ed')
    for u,v in zip(a,b):
        dot(58+28*u,698-23*v)
    for x,m,t in [(505,a<=np.median(a),'Low'),(635,a>np.median(a),'High')]:
        whiskers(x,b[m],lambda v:698-v*23)
        label(x-26,726,f'{t} n={sum(m)}')
    pts=[]
    for k in [1,3,5,10,20,30,40,50]:
        v=np.mean([float(r[f'gain{k}']) for r in two])
        pts.append((795+k*5.7,688-v*320))
        dot(*pts[-1])
        if k in (1,10,20,30,40,50):
            label(790+k*5.7,716,k)
    line(pts)
    for t in (0,.25,.5):
        label(762,692-320*t,t,11)
    label(25,763,'Boxes show quartiles and range. Heatmap indices follow the archived action order. Ties receive fractional weight.')
    path=OUT/'splits/figures'
    path.mkdir(exist_ok=True)
    (path/'validation.svg').write_text(''.join(svg)+'</g></svg>')


if __name__=='__main__':
    render()

