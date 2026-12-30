"""Create a local-only timeline from original observation bytes; never publish the HTML."""
import json
import sys
import base64
from hashlib import sha256
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def inspect(root,out):
    out.mkdir(parents=True,exist_ok=True)
    frames=[]
    decisions=[]
    previous=None
    for path in sorted(root.glob("obs*/request.json")):
        def read(k):
            f=path.with_name(k+".json")
            return json.loads(f.read_bytes()) if f.exists() else None
        o=read("request")
        pics={}
        for im in o["images"]:
            assert sha256(base64.b64decode(im["data_base64"])).hexdigest()==im["sha256"]
            pics[im["camera_id"]]=im["data_base64"]
        T=np.array(read("fk"))
        p=o["conversion_evidence"]["raw_pulses"]
        frame=dict(id=o["request_id"],xyz=(T[:3,3]*1000).tolist(),pulse=p,imgs=pics)
        frames.append(frame)
        r=read("reply")
        if r is None:
            continue
        steps=read("steps")
        node=read("node")
        step=steps[0]
        v=np.array(step["mm"])
        cos=None if previous is None or not np.linalg.norm(previous)*np.linalg.norm(v) else float(
            np.dot(previous,v)/(np.linalg.norm(previous)*np.linalg.norm(v)))
        previous=v
        frame["step"]=step
        row=dict(id=r["id"],pulse=p,xyz=frame["xyz"],state=r["state"],predicted_mm=v.tolist(),
                 predicted_deg=step["deg"],length_mm=float(np.linalg.norm(v)),cosine=cos,
                 path_mm=sum(float(np.linalg.norm(s["mm"])) for s in steps),grip=r["a"][0][-1],
                 margin=[min(q-2,998-q) for q in p[:5]],target=(read("ik") or {}).get("pulse"),
                 rtt=r["rtt"],timing=read("timing"),age_s=node["age_s"],rss_kb=node["rss_kb"],
                 elapsed=node["elapsed"],sent=path.with_name("motion.jsonl").exists() and
                 '"sent"' in path.with_name("motion.jsonl").read_text(),next_id=(read("result") or {}).get("next_id"),
                 clearance=read("clearance"))
        result=read("result") or {}
        if "kind" in result:
            substeps=[]
            for sub in sorted(path.parent.glob("step[0-9][0-9]")):
                def part(k):
                    item=sub/(k+".json")
                    return json.loads(item.read_bytes()) if item.exists() else {}
                log=sub/"motion.jsonl"
                substeps.append(dict(index=sub.name,target=part("ik").get("pulse"),
                    actual=part("result").get("actual"),fk=part("result").get("actual_fk"),
                    clearance=part("clearance"),sent=log.exists() and '"sent"' in log.read_text()))
            row.update(sent=any(q["sent"] for q in substeps),substeps=substeps,
                       kind=result["kind"],reason=result["reason"],target=None)
            frame.update(prefix=steps[:len(substeps)],result=result)
        decisions.append(row)
    fk={json.loads(p.read_bytes())["id"]:np.array(json.loads(p.with_name("fk.json").read_bytes()))
        for p in root.glob("obs*/node.json")}
    for r in decisions:
        if r["next_id"]:
            if not r["sent"]:
                continue
            a,b=fk[r["id"]],fk[r["next_id"]]
            d=(b[:3,3]-a[:3,3])*1000
            r.update(actual_mm=d.tolist(),actual_length_mm=float(np.linalg.norm(d)),
                     actual_deg=np.degrees(Rotation.from_matrix(b[:3,:3]@a[:3,:3].T).as_rotvec()).tolist())
    rows=[{k:v for k,v in r.items() if k not in ("id","next_id")} for r in decisions]
    (out/"metrics.json").write_text(json.dumps(rows,indent=2,allow_nan=False)+"\n")
    (root/"timeline.html").write_text(PAGE.replace("DATA_HERE",json.dumps(frames).replace("<","\\u003c")))


PAGE="""<!doctype html><meta charset="utf-8"><title>JetRover · V13</title>
<style>body{background:#102335;color:white;font:16px system-ui;max-width:1300px;margin:2% auto}
img{width:49%;vertical-align:middle}button{padding:10px;margin:3px;border-radius:6px}
input{width:42%}pre{font-size:15px;white-space:pre-wrap}summary{cursor:pointer}svg{width:100%;height:145px}</style>
<h2>JetRover · V13　双相机观测回放</h2>
环境 RGB　　　　　　　　　　　　　　　　　　　　　　腕部 D405
<div><img id="a"><img id="b"></div>
<button onclick="show(i-1)">上一帧</button><button onclick="play()">播放 / 暂停</button>
<button onclick="show(i+1)">下一帧</button><input type="range" id="slide" min="0" oninput="show(+this.value)">
<span id="idx"></span><pre id="text"></pre><svg viewBox="0 0 900 145" id="chart"></svg>
<p>名义 FK 各轴按自身范围显示，点击节点定位。等间隔回放，每帧一份观测，并非实时视频。</p>
<div id="gallery"></div>
<script>
const fs=DATA_HERE,$=id=>document.getElementById(id),url=(f,k)=>'data:image/png;base64,'+f.imgs[k+'_rgb'];
let i=0,timer=null;
$('slide').max=fs.length-1;
function show(n){i=Math.max(0,Math.min(fs.length-1,n));const f=fs[i];
$('a').src=url(f,'environment');$('b').src=url(f,'wrist');$('slide').value=i;
$('idx').textContent='观测 '+i+' / '+(fs.length-1);
$('text').textContent=f.id+'    Pulse '+f.pulse+'    FK mm '+f.xyz.map(v=>v.toFixed(2))+'    候选 Δmm '+(f.step?.mm.map(v=>v.toFixed(2))||'—')+'    '+(f.result?.kind||'')+'    已执行 '+(f.result?.completed??'—');
$('chart').innerHTML=[0,1,2].map(k=>{let d=fs.map(f=>f.xyz[k]),m=Math.min(...d),M=Math.max(...d);
let pt=d.map((v,j)=>[25+300*k+240*j/Math.max(1,d.length-1),125-92*(v-m)/(M-m||1)]);
return '<text fill="white" x="'+(20+300*k)+'" y="18">'+'XYZ'[k]+' '+m.toFixed(1)+' … '+M.toFixed(1)+' mm</text><polyline points="'+pt.join(' ')+'" stroke="#40c1cd" fill="none"/>'+pt.map(([x,y],j)=>'<circle onclick="show('+j+')" fill="'+(i==j?'orange':'white')+'" r="'+(i==j?6:3)+'" cx="'+x+'" cy="'+y+'"/>').join('')}).join('')}
function play(){if(timer){clearInterval(timer);timer=null;return}timer=setInterval(()=>show((i+1)%fs.length),1200)}
for(let mode of ['environment','wrist','both']){
let group=document.createElement('details');group.innerHTML='<summary>'+({environment:'环境序列',wrist:'腕部序列',both:'同步并排'})[mode]+'</summary>';
for(let [j,f] of fs.entries()){let div=document.createElement('div');div.textContent='观测 '+j+' · '+f.xyz.map(v=>v.toFixed(1))+' mm';group.append(div);
for(let k of mode==='both'?['environment','wrist']:[mode]){let im=new Image();im.loading='lazy';im.src=url(f,k);im.onclick=()=>{show(j);scrollTo(0,0)};group.append(im)}}$('gallery').append(group)}
show(0)</script>"""


if __name__=="__main__":
    inspect(*map(Path,sys.argv[1:]))
