"""Local-only monitor; controls can inhibit a batch but never initiate one."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.request import urlopen
import sys

PAGE="""<!doctype html><meta charset=utf-8><title>JetRover · V11</title>
<style>body{background:#10202d;color:#eff;font:16px system-ui;margin:2% auto;max-width:1100px}
img{width:49%;border-radius:10px}button{padding:12px 28px;margin-right:12px;border:0;border-radius:8px;font-weight:bold}
pre{white-space:pre-wrap;color:#aff;font-size:14px}header{position:sticky;top:0;background:#10202d;padding:10px}</style>
<header><button onclick="control('STOP')" style="background:#ff654f">停止 STOP</button>
<button onclick="control('PAUSE')">本步后暂停</button><button onclick="control('RESUME')">解除暂停</button>
<span id="badge"></span></header>
环境相机　/　腕部 D405 · 实时预览，模型用帧以 ID 为准<br>
<img id="environment"><img id="wrist">
<pre id="info"></pre><svg id="plot" width="100%" viewBox="0 0 680 150"></svg><pre id="steps"></pre>
<script>
const el=id=>document.getElementById(id), fmt=a=>a?.map(v=>v.toFixed(3)).join(' ')||'—';
async function control(c){try{if(!(await fetch('/'+c,{method:'POST',headers:{'X-V11':'1'}})).ok)throw Error()}
catch{alert('控制未送达，必要时现场断电')}}
for(let k of ['environment','wrist']){let im=el(k), load=()=>im.src='/'+k+'.jpg?'+Date.now();
im.onload=()=>setTimeout(load,180);im.onerror=()=>{im.alt='画面中断';setTimeout(load,1000)};load()}
async function refresh(){
try{let d=await (await fetch('/state')).json(),r=d.prediction,c=d.config;
el('badge').textContent=d.phase+' · 轮 '+(d.cycle||0)+'/'+d.total+' · 子步 '+d.substep+'/'+d.horizon+' · 发令 '+d.sent+'/'+d.total*d.horizon+' · '+d.control;
let box=d.limits?.xyz_mm, margin=box&&d.xyz?box.map(([lo,hi],k)=>Math.min(d.xyz[k]-lo,hi-d.xyz[k])):[];
el('info').textContent=[d.reason||'', '工作区最近边界 XYZ mm '+fmt(margin)+'  本轮实测终点 '+(d.executed||[]).map(e=>fmt(e.actual_fk.slice(0,3).map(v=>1000*v[3]))).join(' | '),c?(d.live?'真实执行':'只读预览')+' · '+c.model.name+'  seed '+c.model.seed+'  State '+c.model.state_enabled+'  '+c.state.adapter+' → '+c.action.adapter+'   '+c.experiment.prompt:'',
'关节 rad '+fmt(d.joints)+'   最近运动 s '+(d.last?.execution_s?.toFixed(3)||'—'),
'归一化 '+fmt(r?.normalized)+'   bins '+(r?.bins||'—'),
'限制 '+JSON.stringify(d.limits||{})+' '+JSON.stringify(c?.motion||{})+' 夹爪 '+c?.action.gripper_mode,
'反馈 Pulse '+d.pulse+'   FK mm '+fmt(d.xyz),
'本次预测 ID '+(r?.id||'—')+'   GPU '+r?.ms.toFixed(1)+' ms   往返 '+r?.rtt.toFixed(2)+' s',
'模型 State  '+fmt(r?.state),'当前目标 '+(d.target||'—')+'   最近完成反馈 '+(d.last?.actual||'—')].join('\\n');
if(!r){el('plot').innerHTML='';el('steps').textContent=''}if(r){let points=[r.fk.slice(0,3).map(v=>v[3]*1000),...d.steps.map(s=>s.xyz)];
el('plot').innerHTML=['XY','XZ'].map((l,i)=>{
let xy=points.map(p=>[170+340*i+1.4*(p[0]-points[0][0]),75-1.4*(p[i+1]-points[0][i+1])]);
let actual=(d.trajectory||[]).map(p=>[170+340*i+1.4*(p[0]-points[0][0]),75-1.4*(p[i+1]-points[0][i+1])]);
return '<polyline points="'+actual.join(' ')+'" stroke="#87ef80" fill="none"/><text x="'+(10+340*i)+'" y="18" fill="white">'+l+' mm</text><polyline points="'+xy.join(' ')+'" stroke="cyan" fill="none"/><polyline points="'+xy.slice(0,1+d.horizon).join(' ')+'" stroke="orange" stroke-width="4"/>'+xy.map(p=>'<circle cx="'+p[0]+'" cy="'+p[1]+'" r="2" fill="white"/>').join('')}).join('');
el('steps').textContent='反馈绿色 · 请求前缀橙色 · 原始动作 7 维 → ΔXYZ mm / 旋转向量 deg\\n'+d.steps.map((s,i)=>(i+1)+'   '+fmt(r.a[i])+'  →  '+fmt(s.mm)+' / '+fmt(s.deg)).join('\\n')}
}catch{el('badge').textContent='监控连接中断'}setTimeout(refresh,300)}refresh()
</script>"""


def main(home,port=8768):
    def active():
        if (home/"latest").exists():
            return home/(home/"latest").read_text().strip()
        return home/"inactive"
    import json
    class Page(BaseHTTPRequestHandler):
        def log_message(self,*args):
            pass
        def send(self,data,mime):
            self.send_response(200)
            self.send_header("Content-Type",mime)
            self.send_header("Cache-Control","no-store")
            self.send_header("X-Frame-Options","DENY")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            root=active()
            path=self.path.split("?")[0]
            if path=="/":
                return self.send(PAGE.encode(),"text/html; charset=utf-8")
            if path=="/state":
                status=root/"status.json"
                d=json.loads(status.read_text()) if status.exists() else dict(phase="等待终端",done=0)
                d["control"]=" ".join(k for k in ("STOP","PAUSE") if (root/k).exists())
                return self.send(json.dumps(d).encode(),"application/json")
            if path in ("/wrist.jpg","/environment.jpg"):
                try:
                    with urlopen("http://127.0.0.1:8765"+path,timeout=2) as resp:
                        return self.send(resp.read(),"image/jpeg")
                except OSError:
                    return self.send_error(503)
            self.send_error(404)

        def do_POST(self):
            root=active()
            if (self.headers.get("X-V11")!="1" or self.headers.get("Host") not in
                    ("127.0.0.1:18768",f"127.0.0.1:{port}") or not root.is_dir()):
                return self.send_error(403)
            if self.path=="/RESUME":
                (root/"PAUSE").unlink(missing_ok=True)
            elif self.path in ("/STOP","/PAUSE"):
                (root/self.path[1:]).touch()
            else:
                return self.send_error(404)
            self.send(b"ok","text/plain")

    ThreadingHTTPServer(("127.0.0.1",port),Page).serve_forever()


if __name__=="__main__":
    main(Path(sys.argv[1]))
