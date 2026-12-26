"""Validate historical D1 envelopes without ROS or OpenPI."""
import base64
from hashlib import sha256
import json
import numpy as np
from scipy.spatial.transform import Rotation


def noise(seed):
    return np.random.default_rng(seed).normal(size=(10,32)).astype(np.float32)


def read_pair(root, i):
    d = json.loads((root/f"{i}.json").read_bytes())
    m = json.loads((root/"meta.json").read_bytes())[4*i]
    if (d["request_id"] != m["observation_id"] or d["simulated"] or d["execution_enabled"] or d["execution_allowed"] or
            not d["feedback_report"]["complete"] or d["gripper"]["simulated"] or
            d["conversion_evidence"]["raw_pulses"] != m["joint_pulse"] or
            not np.allclose(d["joints"]["positions"], m["joint_rad"], atol=1e-7) or
            d["gripper"]["position"] != m["gripper_state"]["position"]):
        raise ValueError("feedback mismatch")
    sync = m["synchronization_quality"]
    stamps = [sync[k+"_receive_monotonic_s"] for k in ("environment","wrist")]
    span = np.ptp(stamps+[b*1e-9 for a,b in m["feedback_timestamp"]])
    if sync["status"] != "paired" or not span <= .1 or len(m["feedback_timestamp"]) != 6:
        raise ValueError("D1 pairing")
    images = {}
    for a in d["images"]:
        key = a["camera_id"]
        blob = base64.b64decode(a["data_base64"],validate=True)
        if a["codec"]!="png" or a["pixel_encoding"]!="rgb8" or not sha256(blob).hexdigest()==a["sha256"]==m[key]:
            raise ValueError("image integrity")
        try:
            from PIL import Image
        except ImportError:
            import cv2
            rgb = cv2.imdecode(np.frombuffer(blob,np.uint8),cv2.IMREAD_COLOR)[:,:,::-1].copy()
        else:
            from io import BytesIO
            rgb = np.asarray(Image.open(BytesIO(blob)).convert("RGB"))
        if rgb.shape != (a["height"],a["width"],3):
            raise ValueError("RGB dimensions")
        images[key] = rgb
    if len(d["images"])!=2 or m["environment_rgb"]==m["wrist_rgb"] or images["environment_rgb"].shape!=(360,640,3) or images["wrist_rgb"].shape!=(480,848,3):
        raise ValueError("expected native dual RGB")
    return m, {"observation/image":images["environment_rgb"],"observation/wrist_image":images["wrist_rgb"]}


def state(T, fingers=(0.,0.)):
    return np.r_[T[:3,3],Rotation.from_matrix(T[:3,:3]).as_rotvec(),fingers].astype(np.float32)


def mapping(T, base, tool, scale=1., origin=None):
    """J base -> L base, right tool transform. Scale offsets in L axes."""
    pose = base @ T @ tool
    center = np.zeros(3) if origin is None else origin
    if np.any(np.asarray(scale)<=0):
        raise ValueError("positive scale required")
    pose[:3,3] = center + scale*(pose[:3,3]-center)
    return pose


def relative(J0,L0,R):
    base = np.eye(4)
    base[:3,:3] = R
    base[:3,3] = L0[:3,3]-R@J0[:3,3]
    tool = np.eye(4)
    tool[:3,:3] = (R@J0[:3,:3]).T@L0[:3,:3]
    return base,tool


def inverse_step(T,dp,dR,base,tool,scale=1.):
    """Undo source spatial increment, including rotating tool lever arm."""
    R = base[:3,:3]
    Q = R.T@dR@R
    lever = T[:3,:3]@tool[:3,3]
    return R.T@(dp/np.asarray(scale)) + lever-Q@lever, Q


def workspace(T,j_bounds,l_bounds):
    lo,hi = np.asarray(j_bounds)
    a,b = np.asarray(l_bounds)
    if np.any(hi<=lo) or np.any(b<=a):
        raise ValueError("degenerate bounds")
    out = T.copy()
    out[:3,3] = a+(T[:3,3]-lo)*(b-a)/(hi-lo)
    return out


def conditions(stage, poses, i, bounds):
    T = poses[i]
    s = state(T)
    zero = np.zeros(8,np.float32)
    if stage=="pilot":
        yield from [("A0",False,zero),("A1",False,s),("A1r",False,s),
                    ("B0",True,zero),("B1",True,s),("B1r",True,s)]
        for k,d in enumerate([.1,.1,.1,.2]):
            yield f"B{k+2}",True,s+np.eye(8,dtype="f")[k]*d
        yield "B6",True,s+np.array([0]*6+[.02,-.02],dtype="f")
        return
    lo,hi = bounds
    center = (lo+hi)/2
    if stage in ("scan","center"):
        if stage=="center":
            T = np.eye(4)
            T[:3,3] = center[:3]
            T[:3,:3] = Rotation.from_rotvec(center[3:6]).as_matrix()
            s = state(T,center[6:])

        yield "B1",True,s
        for j,axis in enumerate("xyzXYZ"):
            for value in ([-100,-50,-20,-10,10,20,50,100] if j<3 else [-20,-10,-5,5,10,20]):
                t = T.copy()
                if j<3:
                    t[j,3] += value*.001
                else:
                    t[:3,:3] = Rotation.from_rotvec(np.eye(3)[j-3]*np.deg2rad(value)).as_matrix()@T[:3,:3]
                yield f"{axis}:{value}",True,state(t,s[6:])
        for u in (0,.25,.5,.75,1):
            yield f"g:{u}",True,state(T,lo[6:]+[u,1-u]*(hi[6:]-lo[6:]))
        return
    # Fixed diagnostic assumptions, not a calibration or fit to outcomes.
    L0 = np.eye(4)
    L0[:3,3] = center[:3]
    L0[:3,:3] = Rotation.from_rotvec(center[3:6]).as_matrix()
    base,tool = relative(poses[0],L0,np.eye(3))
    frame = mapping(T,base,np.eye(4))
    normalized = workspace(T,poses[0][:3,3]+np.array([[-.1]*3,[.1]*3]),bounds[:,:3])
    ref = mapping(T,base,tool,1.,L0[:3,3])
    wrong = s.copy()
    wrong[0] += .1
    for j,x in enumerate([zero,zero,s,state(frame),state(normalized),state(ref),wrong,
                          state(poses[(i+1)%len(poses)]),center]):
        yield f"E6-{j}",j!=0,x.astype(np.float32)
