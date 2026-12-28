"""Independent offline check of I6 transcription, Python 3.10+. No robot interface."""
import sys,csv,hashlib,math
from math import radians,sin,cos,dist
from pathlib import Path
summary,urdf,config=map(Path,sys.argv[1:])
for path,h in [(urdf,'47f65164e846490d5ca99ee4e3c6d88ff0902f9b976f73ac6978b99c10248851'),(config,'d0b7ad3eed5688702988dd0ccacbaea692f67e68cdd37273ab1e277300a26c19')]:
    if hashlib.sha256(path.read_bytes()).hexdigest()!=h: raise ValueError('model/config mismatch')
def fk(p):
    a,b,c,d,e=[radians((500-x)*.24) for x in p]
    # joint1 and 5 about -Z, 2..4 about +Y, all translations along Z after joint1
    links=[(129.416446394797,b),(129.444631186569,b+c),(134.4833339503674,b+c+d)]
    r=sum(l*sin(t) for l,t in links)
    return (25.1328065010765+r*cos(a),-r*sin(a),111.2674893119399+sum(l*cos(t) for l,t in links))
def delta(a,b):return [x-y for x,y in zip(a,b)]
def fmt(v):return ' '.join(f'{x:.2f}' for x in v)
if not __debug__:
    raise ValueError("run without -O")
with summary.open() as f:
    rows=list(csv.DictReader(f))
print("# I6 · 2026-12-28 转录复核（单位 mm）\n")
print("基于 [summary.csv](summary.csv) 与名义模型，未取得车端原始证据。Tag 与反馈 FK 控制点不同。两段中断只供诊断。\n")
assert len(rows)==len(set(r['segment'] for r in rows))==13
assert [r['segment'] for r in rows if r['supervision']!='complete']==['Return1','Down']
print('|段|目标|指令|量化 FK|反馈 FK|向量误差|FK 转角°|Tag 距离 / 转角°¹|动态帧¹|监督¹|')
print('|---|---|---:|---:|---:|---:|---:|---:|---|---|')
other=[];ratios=[];errors=[]
for r in rows:
    name=r['segment']; cond=r['condition']
    s,t,l=[list(map(int,r[k+'_pulses_1_to_5'].split())) for k in ('start','target','late')]
    a,b,c=map(fk,(s,t,l))
    if name=='First':A=a;B=(a[0]+10,*a[1:])
    cmd=float(r['command_mm'])
    g={'fixed_A':A,'fixed_B':B}.get(cond)
    if g is None:g=[x+(cmd*(1 if cond[0]=='+' else -1) if ax==cond[1] else 0) for ax,x in zip('XYZ',a)]
    vals=[dist(a,g),dist(a,b),dist(a,c),dist(c,g),*delta(c,a)]
    ref=[float(r[k]) for k in ('command_mm','quantized_fk_mm','feedback_fk_mm','fk_vector_error_mm')]+list(map(float,r['feedback_fk_xyz_mm'].split()))
    errors.extend(map(abs,delta(vals,ref)))
    if max(errors)>.00501:raise ValueError((name,vals,ref))
    assert s[4]==t[4]==l[4]
    yaw,pitch=[radians(x*.24/2) for x in (l[0]-s[0],sum(delta(l,s)[1:4]))]
    rot=math.degrees(2*math.acos(abs(cos(yaw)*cos(pitch))))
    sens=[dist(b,fk(t[:i]+[l[i]]+t[i+1:])) for i in range(5)]
    tag=float(r['tag_mm']); v=list(map(float,r['tag_camera_xyz_mm'].split()))
    assert abs(math.hypot(*v)-tag)<.014
    assert abs(tag-cmd-float(r['tag_minus_command_mm']))<.015
    pct=float(r['tag_completion_pct'])
    assert (tag-.005)*100/(cmd+.005)<=pct+.05 and (tag+.005)*100/(cmd-.005)>=pct-.05
    if abs(tag*100/cmd-pct)>.050001:ratios.append(f'{name} {tag*100/cmd:.1f}%（原 {pct}%）')
    print(f"|{name}|{cond}|"+'|'.join(f'{x:.2f}' for x in vals[:4])+f"|{rot:.2f}|{tag:.2f} / {r['tag_rotation_deg']}|{r['valid_dynamic_frames']}/{r['total_dynamic_frames']}|"+('完整' if r['supervision']=='complete' else '中断')+'|')
    other.append(f"|{name}|{fmt(delta(c,a))}|{r['tag_camera_xyz_mm']}|{' '.join(map(str,delta(t,l)))}|{fmt(sens)}|{dist(g,b):.2f}|")
print(f'\n¹ 来自终端转录，未复核原始记录。距离均为 mm。91 个数值与 CSV 的最大绝对差为 {max(errors):.6f} mm。已核对每段指令距离、两项 FK 距离、向量误差及三个分量。固定目标按 First 起点 A 和 A 前方 10 mm 的 B 计算。FK 转角是起点至晚端点的名义相对旋转角，J5 读数保持。')
print('\n用显示距离重算完成率，差异为 '+ '、'.join(ratios)+'。全部与距离及百分比舍入区间相容，保留原值。Tag 向量模长及距离差亦通过舍入容差检查。')
print('\n## 逐段误差归因\n\n|段|基座 FK XYZ|相机 Tag XYZ¹|目标减晚端点 Pulse|J1 至 J5 单轴替换影响 mm|量化目标位置误差 mm|\n|---|---|---|---|---|---:|')
print(*other,sep='\n')
from itertools import combinations
from statistics import mean
def point(name,k):
    r=next(r for r in rows if r['segment']==name)
    return fk(list(map(int,r[k+'_pulses_1_to_5'].split())))
ends=[point(n,'late') for n in ('First','B2','B3')]
center=list(map(mean,zip(*ends)))
print('\n## 固定 B 点与往返\n')
print(f"由 First、B2、B3 晚端点复算，名义 FK 到三点质心的三维 RMS 为 {math.sqrt(mean(dist(x,center)**2 for x in ends)):.3f} mm，最大两两距离 {max(dist(x,y) for x,y in combinations(ends,2)):.3f} mm。质心距目标 B 为 {dist(center,B):.3f} mm。B2 起点至 Return3 晚端点相距 {dist(point('B2','start'),point('Return3','late')):.3f} mm。")
