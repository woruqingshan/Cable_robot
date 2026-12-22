"""CPU inspection only. No action response or actuator imports."""
import hashlib
import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from urllib.request import Request, urlopen

import numpy as np
from PIL import Image, ImageOps
from scipy.spatial.transform import Rotation
from vla_protocol import codec
from vla_protocol.research import ResearchObservation
from vla_server.libero_camera import LiberoCameraAdapter, LiberoCameraConfig


def observation(o, tr):
    feedback = o.feedback_report
    channels = feedback['channels']
    p = o.conversion_evidence['raw_pulses']
    if (not feedback['complete'] or [c['servo_id'] for c in channels] != [1,2,3,4,5,10]
            or p != [c['raw_pulse'] for c in channels] or any(c['error'] for c in channels)
            or any(type(v)!=int or not 0<=v<=1000 for v in p)):
        raise ValueError('feedback mismatch')
    q = tr.q(np.asarray(p))
    if not np.allclose(q,o.joints.positions,atol=1e-6,rtol=0):
        raise ValueError('joint mapping mismatch')
    t = o.timing_evidence
    if not all(0<=t[k]<=limit for k,limit in [('feedback_receive_age_s',.5),
            ('receive_pair_difference_s',.1),('camera_to_camera_skew_s',.05)]):
        raise ValueError('receive skew')
    images = {i.camera_id:i for i in o.images}
    if set(images)!={'environment_rgb','wrist_rgb'} or len({i.sha256 for i in o.images})!=2:
        raise ValueError('distinct images required')
    return dict(observation_id=o.request_id, joint_pulse=p, joint_rad=q.tolist(),
                gripper_state=o.gripper.model_dump(), nominal_fk=tr.fk(np.asarray(p)).tolist(),
                feedback_timestamp=[[c['read_started_at_ns'],c['response_received_at_ns']] for c in channels],
                camera_timestamps={k:i.stamp.nanoseconds for k,i in images.items()},
                synchronization_quality={k:v for k,v in t.items() if k!='camera_provenance'},
                calibration_status='nominal_only', model_input_validity='real_state_unmapped',
                language_instruction=o.instruction, **images)


def rigid(t):
    a=np.asarray(t,dtype=float)
    if (a.shape!=(4,4) or not np.isfinite(a).all() or not np.allclose(a[3],[0,0,0,1])
            or not np.allclose(a[:3,:3].T@a[:3,:3],np.eye(3),atol=1e-6)
            or not np.isclose(np.linalg.det(a[:3,:3]),1)):
        raise ValueError('invalid SE3')
    return a


def libero_state(obs, world_base, nominal_eef, fingers_m):
    """Only with externally reviewed world/base, tool alignment and paired finger mapping."""
    pose=rigid(world_base)@rigid(obs['nominal_fk'])@rigid(nominal_eef)
    fingers=np.asarray(fingers_m)
    if fingers.shape!=(2,) or not np.isfinite(fingers).all():
        raise ValueError('missing Panda finger coordinates')
    return np.r_[pose[:3,3],Rotation.from_matrix(pose[:3,:3]).as_rotvec(),fingers].astype(np.float32)


def normalize(x,lo,hi):
    x,lo,hi=map(np.asarray,(x,lo,hi))
    if any(a.shape!=(8,) or not np.isfinite(a).all() for a in (x,lo,hi)) or (hi<lo).any():
        raise ValueError('invalid quantiles')
    return np.pad(2*(x-lo)/(hi-lo+1e-6)-1,(0,24))

def inspect(body,tr,folder):
    o=codec.loads(body,ResearchObservation)
    data=observation(o,tr)
    binding=LiberoCameraAdapter(LiberoCameraConfig(allow_host_receive_diagnostic=True)).bind(o)
    arrays={}
    for key,name in [('observation/image','environment_rgb'),('observation/wrist_image','wrist_rgb')]:
        pixels=binding.images[key]
        raw=data.pop(name)
        arrays[name]=pixels
        resized=ImageOps.pad(Image.fromarray(pixels),(224,224),method=Image.Resampling.BILINEAR)
        arrays[name+'_preview']=np.asarray(resized,dtype=np.float32)/127.5-1
        data[name]=dict(shape=list(pixels.shape),sha256=raw.sha256,role=key)
    data.update(state_mode='diagnostic_zero_only',gpu=False,physical_sync=False,
                masks=[True,True,False],request_sha256=hashlib.sha256(body).hexdigest())
    folder.mkdir(exist_ok=False)
    (folder/'request.json').write_bytes(body)
    np.savez_compressed(folder/'input.npz',**arrays,diagnostic_zero=np.zeros(8,np.float32))
    return data


def mock(path,folder,tr):
    body=codec.dumps(codec.loads(path.read_bytes(),ResearchObservation))
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            if self.path!='/v1/inspect':
                return self.send_error(404)
            try:
                data=inspect(self.rfile.read(int(self.headers['Content-Length'])),tr,folder)
                reply=json.dumps(data,allow_nan=False).encode()
            except Exception as e:
                print(repr(e),file=sys.stderr)
                return self.send_error(422)
            self.send_response(200)
            self.send_header('Content-Type','application/json')
            self.end_headers()
            self.wfile.write(reply)
    with HTTPServer(('127.0.0.1',0),Handler) as server:
        threading.Thread(target=server.handle_request,daemon=True).start()
        start=time.monotonic()
        with urlopen(Request(f'http://127.0.0.1:{server.server_port}/v1/inspect',data=body,
                            headers={'Content-Type':'application/json'}),timeout=20) as r:
            data=json.load(r)
        if data['request_sha256']!=hashlib.sha256(body).hexdigest():
            raise ValueError('transport mismatch')
        data['local_round_trip_s']=time.monotonic()-start
        (folder/'metadata.json').write_text(json.dumps(data,indent=2)+'\n')
        print(data['observation_id'],data['joint_pulse'],data['local_round_trip_s'])


if __name__=='__main__':
    from deployment.local.analyze_phase12_drift import rig
    mock(Path(sys.argv[1]),Path(sys.argv[2]),rig())


def state_payload(obs, *, mode, calibration=None):
    """Explicit offline LIBERO state selection. No implicit zero fallback."""
    if mode == 'diagnostic_zero' and calibration is None:
        return dict(mode=mode, state=[0.0]*8, calibration_id=None)
    if mode != 'mapped' or not isinstance(calibration, dict):
        raise ValueError('explicit mapping required')
    ref = calibration.get('id')
    lut = np.asarray(calibration.get('pulse_to_fingers_m'), dtype=float)
    if (not isinstance(ref, str) or not ref.strip() or lut.ndim != 2
            or lut.shape[0]<2 or lut.shape[1]!=3 or not np.isfinite(lut).all()
            or np.any(np.diff(lut[:,0])<=0)):
        raise ValueError('invalid finger calibration')
    p = obs['joint_pulse'][5]
    if not lut[0,0] <= p <= lut[-1,0]:
        raise ValueError('outside calibrated gripper range')
    fingers = [np.interp(p, lut[:,0], col) for col in lut[:,1:].T]
    state = libero_state(obs, calibration['world_base'], calibration['nominal_eef'], fingers)
    if not np.isfinite(state).all():
        raise ValueError('invalid mapped state')
    return dict(mode=mode, state=state.tolist(), calibration_id=ref)
