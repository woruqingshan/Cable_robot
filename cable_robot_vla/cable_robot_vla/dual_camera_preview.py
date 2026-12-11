"""Loopback-only read-only preview, following handeye collector's HTTP/JPEG pattern."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
from urllib.parse import urlsplit
import cv2


def start_preview(snapshot, port):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = urlsplit(self.path).path
            if path == "/":
                payload = """<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>JetRover 双相机</title>
<style>body{font:16px system-ui;margin:24px;background:#17212b;color:#edf4fa}
section{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:16px}
article{background:#25323e;padding:16px;border-radius:12px}img{width:100%;min-height:100px}
small{display:block;margin:8px 0;color:#bdd0df}pre{white-space:pre-wrap;overflow-wrap:anywhere}
@media(max-width:600px){body{margin:12px}section{grid-template-columns:1fr}}
</style><h1>JetRover 双相机预览</h1><p>只读画面 · 不包含运动控制</p>
<p id="pair">等待配对数据</p><p id="feedback">等待真实反馈</p>
<section><article><h2>环境相机</h2><small id="environmentStats">等待图像</small>
<img id="environment" alt="等待环境相机新图像"></article>
<article><h2>腕部相机 D405</h2><small id="wristStats">等待图像</small>
<img id="wrist" alt="等待腕部相机新图像"></article></section>
<details><summary>查看原始诊断</summary><pre id="status"></pre></details>
<script>
const fmt=(v,scale=1)=>Number.isFinite(v)?(v*scale).toFixed(1):'—';
async function tick(){
 try{
  const r=await fetch('/status.json'),s=await r.json();
  for(const id of ['environment','wrist']){
   const age=s[id+'_age_s'],hz=s[id]?.streams?.rgb?.receive_hz;
   document.getElementById(id+'Stats').textContent='接收 '+fmt(hz)+' Hz · 最新帧 '+fmt(age,1000)+' ms'+(age==null||age>.5?' · 过期或缺失':'');
   document.getElementById(id).src='/'+id+'.jpg?t='+Date.now();
  }
  const p=s.pairing||{};
  document.getElementById('pair').textContent=p.status==='paired'
   ?'双图时间差 '+fmt(p.camera_to_camera_skew_s,1000)+' ms · '+(p.pairing_basis==='host_receive_diagnostic'?'主机接收时间诊断':'源时间配对')+' · 未验证物理同步'
   :'双图未配对：'+(p.reason||'等待图像');
  document.getElementById('feedback').textContent='真实反馈：'+
   (s.feedback?.feedback?.valid&&s.feedback_receive_age_s<=.5?'有效':'缺失、无效或过期');
  document.getElementById('status').textContent=JSON.stringify(s,null,2);
 }catch(e){document.getElementById('pair').textContent='预览服务未连接，请检查 SSH 隧道与采集进程';}
}
setInterval(tick,500);tick();
</script></html>""".encode("utf-8")
                content_type = "text/html; charset=utf-8"
            elif path == "/status.json":
                payload = json.dumps(snapshot()[0], allow_nan=False).encode()
                content_type = "application/json"
            elif path in ("/wrist.jpg", "/environment.jpg"):
                role = path[1:-4]
                status, images = snapshot()
                frame = images.get(role)
                if frame is None:
                    self.send_error(503, "waiting for a fresh image")
                    return
                ok, jpeg = cv2.imencode(".jpg", frame)
                if not ok:
                    self.send_error(500)
                    return
                payload, content_type = jpeg.tobytes(), "image/jpeg"
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            try:
                self.wfile.write(payload)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def log_message(self, *_):
            pass
    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server
