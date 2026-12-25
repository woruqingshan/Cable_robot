"""ROS subscriptions only. Read-only HTTP, no motion or device launch."""
import argparse
import os
import json
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

import cv2 as cv
import numpy as np

from deployment.local.phase15_feedback import Stream
from deployment.local.phase16_vision import Tracker, board


def stamp(m):
    return m.header.stamp.sec*10**9+m.header.stamp.nanosec


def serve(state, port):
    folder = os.getenv("TAG_RUN")
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            key = urlsplit(self.path).path
            if key == "/":
                content = Path(__file__).with_name("phase16.html").read_bytes()
                mime = "text/html; charset=utf-8"
            elif key == "/status.json":
                data = dict(state["data"], now=time.monotonic_ns())
                if folder:
                    try:
                        data["marker"] = json.loads((Path(folder)/"live.json").read_text())
                    except (OSError,ValueError):
                        data["marker"] = None
                content = json.dumps(data,allow_nan=False).encode()
                mime = "application/json"
            elif key == "/tag.jpg" and folder and (Path(folder)/"tag.jpg").exists():
                content,mime = (Path(folder)/"tag.jpg").read_bytes(),"image/jpeg"
            elif key == "/environment.jpg" and state.get("jpg"):
                content,mime = state["jpg"],"image/jpeg"
            else:
                return self.send_error(404)
            self.send_response(200)
            self.send_header("Content-Type",mime)
            self.send_header("Cache-Control","no-store")
            self.send_header("Content-Length",str(len(content)))
            self.end_headers()
            try:
                self.wfile.write(content)
            except (BrokenPipeError,ConnectionResetError):
                pass

        def log_message(self,*args):
            pass
    http = ThreadingHTTPServer(("127.0.0.1",port),Handler)
    threading.Thread(target=http.serve_forever,daemon=True).start()
    return http


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data as qos
    from sensor_msgs.msg import Image, CameraInfo
    from servo_controller_msgs.msg import ServosPosition
    from ros_robot_controller_msgs.msg import ServosPosition as Bus
    from deployment.local.phase1_supervised import TOPIC, BUS
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out",type=Path)
    parser.add_argument("--seconds",type=int,default=150)
    parser.add_argument("--port",type=int,default=8767)
    parser.add_argument("--dynamic",action="store_true",
                        help="Leave command echo subscriptions exclusively to the motion supervisor")
    parser.add_argument("--roi-offset", type=int, nargs=2, default=[0, 0])
    parser.add_argument("--g4", action="store_true")
    parser.add_argument("--layout",choices=["original","reboot","pilot"],default="original")
    args = parser.parse_args()
    cv.setNumThreads(1)
    args.out.mkdir(exist_ok=False)
    log = (args.out/"events.jsonl").open("x",buffering=1)
    state = dict(data={})
    server = serve(state,args.port)
    rclpy.init()
    node = rclpy.create_node("phase16_passive_measurement")
    tracker = Tracker(args.layout, g4=args.g4, offset=args.roi_offset)
    worker = ThreadPoolExecutor(max_workers=1)
    pending = None
    def solve_grid(gray,z,info):
        tic = time.monotonic_ns()
        return board(gray,z,*info), (time.monotonic_ns()-tic)/1e6
    depth,info = deque(maxlen=6),[]
    begin = None
    last_board = last_jpeg = 0
    count = 0
    def emit(kind, **fields):
        if begin is None or time.monotonic_ns()-begin < args.seconds*1e9:
            print(json.dumps(dict(kind=kind,**fields),allow_nan=False),file=log)
    def intrinsics(m):
        if not info and (m.width,m.height)==(640,360):
            info.extend([np.array(m.k).reshape(3,3),np.array(m.d)])
            emit("info",k=list(map(float,m.k)),d=list(map(float,m.d)))
    def zimage(m):
        if m.encoding=="16UC1" and (m.width,m.height)==(640,360):
            depth.append((stamp(m),np.frombuffer(m.data,dtype='<u2').reshape(360,m.step//2)[:,:640]))
    def rgb(m):
        nonlocal last_board,last_jpeg,count,pending
        ts = time.monotonic_ns()
        if not info or not depth or m.encoding!="rgb8" or (m.width,m.height)!=(640,360):
            return
        color = np.frombuffer(m.data,dtype=np.uint8).reshape(360,m.step)[:,:1920].reshape(360,640,3)
        gray = cv.cvtColor(color,cv.COLOR_RGB2GRAY)
        st = stamp(m)
        zd,z = min(depth,key=lambda v:abs(v[0]-st))
        if abs(zd-st)>50_000_000:
            z = None
        point = tracker.track(gray,z,*info)
        tracked = time.monotonic_ns()
        frame = dict(t=ts,stamp=st,depth_stamp=zd,point=point,
                     tracking_ms=(tracked-ts)/1e6,callback_wall_ns=time.time_ns(),
                     rejection=tracker.reason or ("depth_sync" if z is None else
                        "depth_support" if not (point or {}).get("xyz") else None))
        count += 1
        state["data"].update(frame=frame,count=count)
        emit("frame",**frame)
        logged = time.monotonic_ns()
        if pending is not None and pending.done():
            grid,elapsed = pending.result()
            state["data"].update(grid=grid,grid_t=last_board)
            emit("grid",t=last_board,grid=grid,solve_ms=elapsed,ready_ns=logged)
            pending = None
        if pending is None and ts-last_board>500_000_000:
            last_board = ts
            pending = worker.submit(solve_grid,gray,z,tuple(info))
        render = time.monotonic_ns()
        if ts-last_jpeg>125_000_000:
            last_jpeg = ts
            img = cv.cvtColor(color,cv.COLOR_RGB2BGR)
            grid = state["data"].get("grid")
            for item,key,c in [(grid,"corners",(245,184,58)),(point,"points",(31,235,169))]:
                if item:
                    for u,v in item[key]:
                        cv.circle(img,(round(u),round(v)),2,c,-1,cv.LINE_AA)
            if point:
                cv.drawMarker(img,tuple(np.rint(point["uv"]).astype(int)),(45,124,255),cv.MARKER_CROSS,16,2)
            state["jpg"] = cv.imencode(".jpg",img)[1].tobytes()
        emit("timing",t=ts,log_ms=(logged-tracked)/1e6,
             preview_ms=(time.monotonic_ns()-render)/1e6)
    stats = dict(layout=args.layout,g4=args.g4,offset=args.roi_offset,commands=0,errors=0,jumps=0,seconds=args.seconds)
    def command(msg):
        stats["commands"] += 1
        emit("command",t=time.monotonic_ns())
    node.create_subscription(CameraInfo,"/environment/rgb/camera_info",intrinsics,qos)
    node.create_subscription(Image,"/environment/depth/image_raw",zimage,qos)
    node.create_subscription(Image,"/environment/rgb/image_raw",rgb,qos)
    if not args.dynamic:
        node.create_subscription(ServosPosition,TOPIC,command,qos)
        node.create_subscription(Bus,BUS+"set_position",command,qos)
    else:
        stats["commands"] = None
    stream = Stream(node)
    prev = None
    try:
        while rclpy.ok():
            try:
                row = list(map(int,stream.next(timeout=5 if prev is None else .45)))
            except (ValueError,RuntimeError,TimeoutError) as exc:
                stats["errors"] += 1
                emit("error",t=time.monotonic_ns(),error=str(exc))
                state["data"].update(stats,pulse=None)
                stream.close()
                stream = Stream(node)
                prev = None
                continue
            if begin is None:
                begin = time.monotonic_ns()
            if prev and row[0]==prev[0]+1 and max(abs(x-y) for x,y in zip(prev[3:],row[3:]))>3:
                stats["jumps"] += 1
            prev = row
            emit("pulse", row=row, t=time.monotonic_ns(),
                 responses=[[c["servo_id"], c["read_started_at_ns"], c["response_received_at_ns"],
                             c["raw_payload_hex"]] for c in stream.last_raw["channels"]])
            if not log.closed and time.monotonic_ns()-begin>=args.seconds*1e9:
                log.close()
                (args.out/"done.json").write_text(json.dumps(stats))
            state["data"].update(stats,pulse=row,begin=begin)
    finally:
        log.close()
        worker.shutdown(wait=True)
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    main()
