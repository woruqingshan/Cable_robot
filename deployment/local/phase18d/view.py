"""Build public charts or add private images to a separate local copy."""
import json,gzip,base64,sys
from pathlib import Path
from plotly.offline import get_plotlyjs
d=Path(sys.argv[1])
rows=list(map(json.loads,gzip.open(d/'rows.jsonl.gz','rt')))
for r in rows:
    for key in ('noise_sha','images','id'):r.pop(key)
    for k in r['ik']:k.pop('q')
photos=[]
if len(sys.argv)>2:
    folder=Path(sys.argv[2])
    for i in range(3):
        photos.append(['data:image/png;base64,'+base64.b64encode((folder/(str(i)+name+'.png')).read_bytes()).decode()
                       for name in ('environment_rgb','_base_0_rgb','wrist_rgb','_left_wrist_0_rgb')])
page="""<!doctype html><meta charset=utf-8><title>D1 · RJ45</title>
<style>body{font:15px system-ui;background:#edf2f5;color:#193952;max-width:1340px;margin:28px auto;padding:0 18px}
section,.bar{display:grid;grid-template-columns:repeat(auto-fit,minmax(420px,1fr));gap:14px;margin:15px 0}
.bar{display:flex;flex-wrap:wrap;position:sticky;top:0;background:#163950;color:white;padding:16px;z-index:3;border-radius:10px}
select{font:inherit;padding:4px;border-radius:4px}article{background:white;border-radius:10px;padding:12px}
img{width:100%;height:auto}figure{margin:0;position:relative}b{position:absolute;color:white;background:#b63400;transform:translate(-50%,-100%);font-size:10px}small{color:#496980}</style>
<h1>RJ45　/　目标与动作响应</h1>
同一临时场景的三次观测 · 固定噪声 · 无真实运动。源 OSC 增量按假设解码，不表示网口位置或真实位移。
<div class=bar>观测 <select id=f></select> 种子 <select id=s></select> 条件 <select id=k></select> 前缀 <select id=h></select> 步</div>
<h3 id=promptText></h3><div id=info></div><section id=photos></section>
<section><article id=scene></article><article id=ik></article><article id=xyz></article><article id=rot></article><article id=grip></article><article id=heat></article><article id=occl></article><article id=table></article></section>
<small>A1/P1 · A2/P4 · A3/P5 · A7/P2 · A8/P3。B1/B2 描述 P1，B3/A5 描述 P5。0 环境，1 腕部。遮挡和裁剪均为人工诊断。热力图使用平移通道，不含夹爪。</small>
<script>"""
js="""
const el=id=>document.getElementById(id), add=(id,vs)=>vs.forEach(v=>el(id).add(new Option(v,v)))
add('f',[0,1,2]);add('s',[...new Set(rows.map(r=>r.seed))]);add('k',[...new Set(rows.map(r=>r.key))]);add('h',[1,3,5,6,10]);el('h').value=10
function draw(){
 const i=+el('f').value,n=+el('h').value,key=el('k').value
 const t=Object.fromEntries(rows.filter(r=>r.i===i&&r.seed==el('s').value).map(r=>[r.key,r]))
 const r=t[key],steps=Array.from({length:n},(_,i)=>i+1)
 el('promptText').textContent=r.prompt
 el('info').textContent='IK 连续通过 '+r.n+'/10　'+(r.n<10?'第 '+(r.n+1)+' 步拒绝 · '+r.ik.at(-1).reason:'仅运动学通过')+'　可编码前缀 '+r.ik.slice(0,r.n).filter((z,i,a)=>a.slice(0,i+1).every(b=>b.pulse)).length+'　推理 '+Math.round(1000*r.elapsed_s)+' ms'
 if(photos.length)el('photos').innerHTML=photos[i].map((src,j)=>'<article>'+['环境 RGB','环境 · 官方 224','腕部 RGB','腕部 · 官方 224'][j]+'<figure><img src="'+src+'">'+(j%2?'':centers[j/2].slice(0,5).map(([x,y],m)=>'<b style="left:'+x*100/(j?848:640)+'%;top:'+y*100/(j?480:360)+'%">P'+(m+1)+'</b>').join(''))+'</figure></article>').join('')
 const plot=(id,a,title,layout={})=>Plotly.react(id,a,{title,height:380,margin:{l:48,r:20,b:48,t:55},...layout},{responsive:true,displaylogo:false})
 const line=(p,name)=>({type:'scatter3d',mode:'lines+markers',marker:{size:3},name,x:p.map(v=>v[0]),y:p.map(v=>v[1]),z:p.map(v=>v[2])})
 plot('scene',[...new Set([key,'A1','A2','A3','A7','A8'])].map(a=>line([[0,0,0],...t[a].path.slice(0,n)],a)),'源控制器 · 累计参考 mm',{scene:{aspectmode:'data'},uirevision:'s'})
 plot('ik',[line(r.ik.slice(0,Math.min(n,r.n)).map(z=>z.fk_mm),'通过节点')],'JetRover 候选 FK · 基座 mm',{scene:{aspectmode:'data'}})
 for(let [id,j,title] of [['xyz',0,'源累计平移 mm'],['rot',3,'累计旋转向量 rad'],['grip',6,'夹爪输出 · 正为闭合']])
 plot(id,(j==6?['G']:['X','Y','Z']).map((name,l)=>({x:steps,y:r.path.slice(0,n).map(p=>p[j+l]),name})),title)
 const diff=(a,b)=>Math.sqrt(t[a].a.slice(0,n).flatMap((v,j)=>v.slice(0,3).map((u,l)=>(u-t[b].a[j][l])**2)).reduce((x,y)=>x+y,0))
 const ks=['A1','B1','B2','A2','A3','A5','B3','A7','A8']
 plot('heat',[{type:'heatmap',x:ks,y:ks,z:ks.map(a=>ks.map(b=>diff(a,b))),colorscale:'Teal'}],'配对平移 L2 · 控制器单位')
 const labels=['A1.0','A1.1','A3.0','A3.1','Y.0','Y.1']
 plot('occl',['target','other','background'].map(name=>({type:'bar',name,x:labels,y:labels.map(l=>diff(l.split('.')[0],l+'.'+name))})),'遮挡相对原图 · 平移 L2')
 el('table').innerHTML='<h3>官方七维动作 / 候选 Pulse</h3>'+steps.map(j=>j+'　'+r.a[j-1].map(v=>v.toFixed(3)).join(' ')+'<br><small>'+(r.ik[j-1]?.accepted?(r.ik[j-1].pulse||'量化拒绝'):'未通过或未求解')+'</small>').join('<br>')
}
document.querySelectorAll('select').forEach(e=>e.onchange=draw);draw()
</script>"""
centers=json.loads((d/'design.json').read_text())['centers']
out=folder/'D1-private.html' if photos else d/'D1.html'
out.write_text(page+get_plotlyjs()+'\n</script><script>const rows='+json.dumps(rows)+',photos='+json.dumps(photos)+',centers='+json.dumps(centers)+';'+js)
