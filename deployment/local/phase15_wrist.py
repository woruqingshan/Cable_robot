"""Passive wrist scene-motion check. No images persisted."""
import json
from pathlib import Path
import sys
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from deployment.local.phase13_feedback import current_reading


def main(out):
    rclpy.init()
    n = rclpy.create_node("p15_wrist_observer")
    bridge = CvBridge()
    cv2.setNumThreads(1)
    previous = None
    frames, samples = [], []

    def wrist(msg):
        nonlocal previous
        ts = time.monotonic_ns()
        gray = bridge.imgmsg_to_cv2(msg, "mono8")
        g = cv2.resize(gray, (424,240), interpolation=cv2.INTER_AREA)
        row = [ts, msg.header.stamp.sec*10**9+msg.header.stamp.nanosec]
        if previous is not None:
            pts = cv2.goodFeaturesToTrack(previous, 180, .015, 8)
            if pts is not None:
                q,ok,err = cv2.calcOpticalFlowPyrLK(previous,g,pts,None,winSize=(17,17),maxLevel=2)
                mask = (ok.ravel()==1) & (err.ravel()<12)
                if mask.sum()>=15:
                    flow = (q-pts).reshape(-1,2)[mask]
                    median = np.median(flow,axis=0)
                    row.extend([int(mask.sum()), *median.tolist(),
                                float(np.median(np.linalg.norm(flow,axis=1)))])
        frames.append(row)
        previous = g

    def pulse(msg):
        ts = time.monotonic_ns()
        d = json.loads(msg.data)
        v = current_reading(d,ts)
        samples.append([ts,d["sequence"],v[1] if v else None,v[0] if v else None])

    n.create_subscription(Image,"/d405/wrist/color/image_rect_raw",wrist,qos_profile_sensor_data)
    n.create_subscription(String,"/idc_vla/real/feedback/pulse_state",pulse,20)
    t = time.monotonic()
    while time.monotonic()-t < 65:
        rclpy.spin_once(n,timeout_sec=.1)
        if not frames and time.monotonic()-t>8:
            raise RuntimeError("no camera frames")
    out.write_text(json.dumps(dict(frames=frames,samples=samples),allow_nan=False))
    print(len(frames),len(samples),sum(len(f)==6 for f in frames))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main(Path(sys.argv[1]))
