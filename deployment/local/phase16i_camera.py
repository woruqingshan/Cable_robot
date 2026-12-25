"""Read-only private camera recorder. Use an empty TAG_RUN per session."""
import os
import json
import time
import cv2 as cv
import numpy as np
import rclpy
from pathlib import Path
from deployment.local.phase16h_tag import Tags
from deployment.local.phase16_live import stamp
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import Image,CameraInfo
from collections import deque


def main():
    w=Path(os.environ['TAG_RUN'])
    cv.setNumThreads(1)
    rclpy.init()
    node=rclpy.create_node("tag_i_read")
    z=deque(maxlen=6)
    tags=[]
    last_preview=0
    misses=0
    f=(w/'tag.jsonl').open('x',buffering=1)
    def info(m):
        if not tags and m.width==640 and m.height==360:
            k=np.array(m.k).reshape(3,3)
            k[:2]*=2
            k[:2,2]+=.5
            tags.append(Tags(k,m.d,{0:.024}))
            roi=k.copy()
            roi[:2,2]-=[360,160]
            tags.append(Tags(roi,m.d,{0:.024}))
            (w/'info.json').write_text(json.dumps(dict(k=list(m.k),d=list(m.d),model=m.distortion_model)))
    def dep(m):
        if m.encoding=='16UC1' and m.width==640 and m.height==360:z.append((stamp(m),np.frombuffer(m.data,'<u2').reshape(360,-1)[:,:640]))
    def rgb(m):
        nonlocal last_preview,misses
        t=time.monotonic_ns()
        if not tags or m.encoding!='rgb8':return
        im=np.frombuffer(m.data,np.uint8).reshape(360,m.step)[:,:1920].reshape(360,640,3)
        s=stamp(m)
        d,a=min(z,key=lambda r:abs(r[0]-s),default=(0,None))
        x,y,width,height,index=(0,0,640,360,0) if misses>=3 else (180,80,280,220,1)
        area=np.s_[y:y+height,x:x+width]
        size=(width*2,height*2)
        depth=None if abs(s-d)>=50000000 else cv.resize(a[area],size,interpolation=cv.INTER_NEAREST)
        out,img=tags[index].frame(cv.resize(im[area],size),s,depth)
        misses=0 if out else misses+1
        for tag in out:
            tag["corners"]=((np.array(tag["corners"])-.5)/2+[x,y]).tolist()
            tag["edges_px"]=(np.array(tag["edges_px"])/2).tolist()
            tag["edge_px"]/=2
            tag["rms_px"]/=2
            tag["reprojection_px"]=(np.array(tag["reprojection_px"])/2).tolist()
            tag["detection_scale"]=2
        print(json.dumps(dict(t=t,stamp=s,depth_stamp=d,tag=out)),file=f)
        if (w/'record').exists():
            cv.imwrite(str(w/(str(t)+'.png')),im[:,:,::-1])
        if t-last_preview>150000000:
            last_preview=t
            overlay=im.copy()
            overlay[area]=cv.resize(img,(width,height))
            cv.imwrite(str(w/'new.jpg'),overlay[:,:,::-1])
            (w/'new.jpg').replace(w/'tag.jpg')
        (w/'new.json').write_text(json.dumps(dict(t=t,stamp=s,tag=out)))
        (w/'new.json').replace(w/'live.json')
    node.create_subscription(CameraInfo,'/environment/rgb/camera_info',info,qos)
    node.create_subscription(Image,'/environment/depth/image_raw',dep,qos)
    node.create_subscription(Image,'/environment/rgb/image_raw',rgb,qos)
    end=time.monotonic()+2400
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.2)
    f.close()
    node.destroy_node()
    rclpy.shutdown()

if __name__=="__main__":
    main()
