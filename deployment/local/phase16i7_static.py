"""Read-only endpoint observation. No motion interface, inference or network export."""
from collections import deque
import hashlib
import json
import sys
import time
from pathlib import Path

import numpy as np
from deployment.local.phase15_feedback import Stream
from deployment.local.phase1_supervised import require, CONFIG_FILE
from deployment.local.analyze_phase12_drift import rig
from cable_robot_vla.hardware_feedback import JointFeedbackConversion

TOPICS = {'environment':'/environment/rgb/image_raw','wrist':'/d405/wrist/color/image_rect_raw'}


def pair(latest,row,previous):
    if latest.keys()!=TOPICS.keys():
        return False
    times=[row[1],row[2]]
    for key,(received,stamp,_) in latest.items():
        if stamp<=previous.get(key,0) or received>row[2]:
            return False
        times.append(received)
    return max(times)-min(times)<=50_000_000


def rgb(msg):
    require(msg.encoding in ('rgb8','bgr8') and msg.step>=3*msg.width,'RGB format')
    a=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)
    a=a[:,:3*msg.width].reshape(msg.height,msg.width,3)
    return a if msg.encoding=='rgb8' else a[:,:,::-1]


def collect(folder):
    import cv2
    import rclpy
    from sensor_msgs.msg import Image,CameraInfo
    from rclpy.qos import qos_profile_sensor_data as qos
    from deployment.local.phase16_live import stamp
    from deployment.local.phase16h_tag import Tags
    tr=rig()
    g=JointFeedbackConversion.from_vendor_file(CONFIG_FILE)
    cfg=g.mapping['r_joint']
    folder.mkdir(mode=0o700,exist_ok=False)
    buffers={k:deque(maxlen=5) for k in TOPICS}
    previous,info={},[]
    samples=[]
    rclpy.init()
    node=rclpy.create_node('i7_static_observe')
    try:
        for key,topic in TOPICS.items():
            def take(msg,name=key):
                buffers[name].append((time.monotonic_ns(),stamp(msg),msg))
            node.create_subscription(Image,topic,take,qos)
        node.create_subscription(CameraInfo,'/environment/rgb/camera_info',
                                 lambda m:info.__setitem__(slice(None),[m]),qos)
        stream=Stream(node)
        deadline=time.monotonic()+15
        while time.monotonic()<deadline and len(samples)<10:
            row=stream.next(timeout=5 if stream.last is None else .45)
            latest={key:frames[-1] for key,buf in buffers.items()
                    if (frames:=[f for f in buf if f[0]<=row[2]])}
            if not info or not pair(latest,row,previous):
                continue
            if samples and row[2]-samples[-1][0][2]<300_000_000:
                continue
            previous={k:v[1] for k,v in latest.items()}
            samples.append((row,latest.copy(),stream.last_raw['channels']))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    require(samples,'no eligible camera pair')
    k=np.array(info[0].k).reshape(3,3)
    k[:2]*=2
    k[:2,2]+=.5
    det=Tags(k,info[0].d,{0:.024})
    records=[]
    for i,(row,frames,channels) in enumerate(samples):
        p=np.array(row[3:])
        images={}
        for key,(t,s,msg) in frames.items():
            im=rgb(msg)
            path=folder/f'{i:02}_{key}.png'
            require(cv2.imwrite(str(path),im[:,:,::-1]),'PNG write')
            images[key]=dict(path=path.name,received_ns=t,camera_ns=s,
                sha256=hashlib.sha256(path.read_bytes()).hexdigest())
            if key=='environment':
                require((msg.width,msg.height)==(info[0].width,info[0].height),'intrinsics size')
                tags,_=det.frame(cv2.resize(im,None,fx=2,fy=2),s)
        require(len({x['sha256'] for x in images.values()})==2,'identical images')
        valid=len(tags)==1 and tags[0]['front'] and not tags[0]['ambiguous'] and (
            tags[0]['rms_px']<1 and min(tags[0]['edges_px'])>40)
        records.append(dict(observation_id=f'{folder.name}-{i:02}',images=images,
            raw_pulse=p.tolist(),joint_position=tr.q(p).tolist(),gripper_pulse=int(p[5]),
            gripper_rad=float((p[5]-cfg['init'])*g.scale*(1 if cfg['max']>cfg['min'] else -1)),
            nominal_fk=tr.fk(p).tolist(),tcp_pose=None,timestamp=row[2],
            feedback_timestamp=[[x['read_started_at_ns'],x['response_received_at_ns']] for x in channels],
            span_ms=(row[2]-min(row[1],*(v[0] for v in frames.values())))/1e6,
            timing='host_receive_diagnostic',calibration_version='uncalibrated',
            robot_model_version=tr.a.sha,configuration_sha=g.configuration_sha256,
            source_sha=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            task_stage='static_post_manual',language_instruction='保持当前位置，记录静态观测',
            station='unassigned',target_position=None,action=None,tag_valid=bool(valid)))
    (folder/'observations.json').write_text(json.dumps(records,indent=2,allow_nan=False))
    print(len(records),'pairs',sum(r['tag_valid'] for r in records),'valid tag',
          max(r['span_ms'] for r in records),'max ms',np.ptp([r['raw_pulse'] for r in records],axis=0))


if __name__=='__main__':
    collect(Path(sys.argv[1]))
