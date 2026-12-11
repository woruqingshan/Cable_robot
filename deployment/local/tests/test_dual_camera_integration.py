"""Software checks for real dual-camera recording and explicit diagnostic time evidence."""
from copy import deepcopy
import io
import json
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
from PIL import Image
import pytest

from cable_robot_vla.real_camera import CameraRecordAdapter
from cable_robot_vla.real_recording import RealRecorder
from cable_robot_vla.research_camera import research_images
from vla_protocol.camera_pairing import FrameBuffer, TimedFrame, pair_environment
from vla_protocol.research import ResearchObservation
from vla_server.libero_camera import LiberoCameraAdapter, LiberoCameraConfig


def message(stamp=100, encoding="bgr8", role="camera", array=None):
    a = np.array([[[10, 20, 30], [40, 50, 60]]], dtype=np.uint8) if array is None else array
    channels = 3 if a.ndim == 3 else 1
    return NS(header=NS(stamp=NS(sec=0, nanosec=stamp), frame_id=role),
              width=a.shape[1], height=a.shape[0], encoding=encoding, is_bigendian=0,
              step=a.shape[1]*channels*a.dtype.itemsize, data=a.tobytes(), array=a)


def frame(stamp=100, received=.9, domain="unverified", role="wrist"):
    return TimedFrame(message(stamp, role=role), stamp, domain, received)


def dual_observation():
    root = Path(__file__).resolve().parents[3]
    data = json.loads((root/"docs/real_operation/experiments/stage1_e2e_20261124/observation_samples/real_observation.json").read_text())
    w,e = frame(),frame(200,.91,role="environment")
    images,timing = research_images(w,[e],now=1.,basis="host_receive_diagnostic")
    data["images"] = images
    data["timing_evidence"].update(timing, image_receive_age_s=.1)
    return ResearchObservation.model_validate(data)


def test_nearest_receive_preserves_unverified_source_clock():
    w = frame(100,.9,"wrist_clock")
    e = frame(9_000_000_000,.91,"environment_clock")
    paired,evidence = pair_environment(w,[e],now=1.,basis="host_receive_diagnostic")
    assert paired is e
    assert evidence["camera_to_camera_skew_s"] == pytest.approx(.01)
    assert evidence["environment_source_stamp_ns"] == 9_000_000_000
    assert evidence["camera_time_semantics_verified"] is False
    assert evidence["physical_synchronization_verified"] is False
    assert pair_environment(w,[e],now=1.)[1]["reason"] == "camera_clock_domain_mismatch"


@pytest.mark.parametrize("env,reason", [
    ([], "environment_missing"),
    ([frame(200,.1)], "environment_stale"),
    ([frame(200,.8)], "camera_skew_exceeded"),
])
def test_missing_stale_unmatched_omit(env,reason):
    paired,evidence = pair_environment(frame(),env,now=1.,basis="host_receive_diagnostic")
    assert paired is None and evidence["reason"] == reason


def test_frame_identity_replay_and_bounded_history():
    b = FrameBuffer(8)
    for i in range(12): assert b.offer(frame(100+i,.9+i*.001))
    assert len(b.frames) == 8
    assert not b.offer(frame(111)) and not b.frames
    assert not b.offer(frame(1))
    assert dict(b.rejections) == {"duplicate":1,"backward":1}
    assert b.offer(frame(112))


def test_fresh_candidate_selected_before_stale_closest():
    w = frame(100,.9)
    p,_ = pair_environment(w,[frame(101,.1),frame(102,.91)],now=1.,
                          basis="source_verified",source_verified=True)
    assert p.source_ns == 102


def test_bgr_payload_and_camera_provenance():
    obs = dual_observation()
    pixel = np.asarray(Image.open(io.BytesIO(obs.images[0].payload())))[0,0]
    assert pixel.tolist() == [30,20,10]
    assert [x.camera_id for x in obs.images] == ["wrist_rgb","environment_rgb"]
    assert obs.timing_evidence["camera_provenance"]["environment_rgb"]["sha256"] == obs.images[1].sha256


def test_cloud_host_diagnostic_requires_explicit_opt_in_and_keeps_roles():
    obs = dual_observation()
    old = LiberoCameraAdapter(LiberoCameraConfig(missing_environment_policy="duplicate_if_unusable"))
    assert old.bind(obs).provenance["camera_mode"] == "duplicated_single_wrist"
    enabled = LiberoCameraAdapter(LiberoCameraConfig(allow_host_receive_diagnostic=True))
    bound = enabled.bind(obs)
    assert bound.provenance["camera_mode"] == "distinct_dual_camera"
    assert bound.provenance["model_slots"]["observation/image"]["camera_id"] == "environment_rgb"
    assert bound.provenance["camera_time_semantics_verified"] is False


@pytest.mark.parametrize("change", [
    {"camera_time_semantics_verified":True},
    {"physical_synchronization_verified":True},
    {"camera_receive_pair_difference_s":.04},
    {"environment_image_receive_age_s":.6},
    {"wrist_receive_monotonic_s":float("nan")},
])
def test_diagnostic_clock_claims_and_bad_numbers_rejected(change):
    data = dual_observation().model_dump()
    data["timing_evidence"].update(change)
    with pytest.raises(ValueError):
        ResearchObservation.model_validate(data)


class Bridge:
    def imgmsg_to_cv2(self,m,desired_encoding):
        if desired_encoding == "bgr8" and m.encoding == "rgb8":
            return m.array[:,:,::-1]
        return m.array


def test_recording_and_intrinsics_isolated_with_legacy_compatibility(tmp_path):
    recorder = RealRecorder(tmp_path,{})
    adapters = [CameraRecordAdapter(recorder, bridge=Bridge(),camera_id=k)
                for k in ("wrist_rgb","environment_rgb")]
    for i,a in enumerate(adapters):
        a.rgb(message(100+i))
        info=NS(header=NS(stamp=NS(sec=0,nanosec=100+i),frame_id=str(i)),width=2,height=1,
                distortion_model="plumb_bob",k=[i]*9,d=[0]*5,r=[0]*9,p=[0]*12)
        a.camera_info("rgb",info)
    assert adapters[0].provenance["png_path"] != adapters[1].provenance["png_path"]
    assert adapters[0].info["rgb"]["k"] != adapters[1].info["rgb"]["k"]
    legacy = CameraRecordAdapter(recorder,bridge=Bridge())
    legacy.rgb(message())
    assert legacy.provenance["png_path"].startswith("camera/")
    recorder.close()


def test_float_depth_preserved_as_npy(tmp_path):
    recorder=RealRecorder(tmp_path,{})
    a=CameraRecordAdapter(recorder,bridge=Bridge(),camera_id="environment_rgb")
    a.depth(message(encoding="32FC1",array=np.array([[1.25,np.nan]],dtype=np.float32)))
    path=next((recorder.path/"cameras/environment_rgb/depth").glob("*.npy"))
    arr=np.load(path,allow_pickle=False)
    assert arr.dtype==np.float32 and arr[0,0]==1.25 and np.isnan(arr[0,1])
    recorder.close()

def test_preview_loopback_images_queries_and_missing_frame():
    import urllib.request
    from urllib.error import HTTPError
    from cable_robot_vla.dual_camera_preview import start_preview
    current={"wrist":np.zeros((2,3,3),dtype=np.uint8),
             "environment":np.full((2,3,3),80,dtype=np.uint8)}
    server=start_preview(lambda:({"ready":True},dict(current)),0)
    try:
        assert server.server_address[0]=="127.0.0.1"
        base="http://127.0.0.1:"+str(server.server_address[1])
        assert "JetRover" in urllib.request.urlopen(base).read().decode()
        assert json.load(urllib.request.urlopen(base+"/status.json"))["ready"]
        for role in current:
            with urllib.request.urlopen(base+"/"+role+".jpg?t=123") as r:
                assert r.headers["Content-Type"]=="image/jpeg" and r.read().startswith(b"\xff\xd8")
        del current["environment"]
        with pytest.raises(HTTPError) as exc:
            urllib.request.urlopen(base+"/environment.jpg")
        assert exc.value.code==503
    finally:
        server.shutdown();server.server_close()


def test_same_physical_device_alias_is_rejected():
    data=dual_observation().model_dump()
    for row in data["timing_evidence"]["camera_provenance"].values():
        row["device_identity"]={"physical_device_id":"same_device"}
    with pytest.raises(ValueError,match="CAMERA_PHYSICAL_IDENTITY_ALIAS"):
        ResearchObservation.model_validate(data)

@pytest.mark.parametrize("variant,reason", [
    ("good",None),
    ("unverified","camera_time_semantics_unverified"),
    ("other_clock","camera_clock_domain_mismatch"),
    ("stale","environment_stale_or_receive_age_missing"),
    ("skew","camera_skew_exceeded"),
])
def test_legacy_strict_cloud_path_is_preserved(variant,reason):
    data=dual_observation().model_dump()
    data["timing_evidence"].pop("pairing_basis")
    data["timing_evidence"]["camera_time_semantics_verified"]=True
    if variant=="unverified":data["timing_evidence"]["camera_time_semantics_verified"]=False
    if variant=="other_clock":data["images"][1]["stamp"]["clock_domain"]="other_clock"
    if variant=="stale":data["timing_evidence"]["environment_image_receive_age_s"]=.6
    if variant=="skew":data["images"][1]["stamp"]["nanoseconds"]+=100_000_000
    adapter=LiberoCameraAdapter(LiberoCameraConfig(missing_environment_policy="duplicate_if_unusable"))
    obs=ResearchObservation.model_validate(data)
    result=adapter.bind(obs)
    assert result.provenance["fallback_reason"]==reason
    if reason is None:
        assert result.provenance["camera_mode"]=="distinct_dual_camera"
        assert adapter.bind(obs).provenance["fallback_reason"]=="environment_repeated_or_time_reversed"
