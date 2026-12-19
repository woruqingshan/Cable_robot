import numpy as np
from deployment.local.analyze_phase16 import compare
from deployment.local.phase16_vision import xyz,Tracker


def test_compare():
    r = np.array([[n,n*10**8,n*10**8+10,500,500,11,187,498,489] for n in range(20)])
    t = np.arange(100)*20_000_000
    uv = np.zeros((100,2))
    z = np.ones((100,3))
    assert compare(r,t,uv,z)['jump']['peak_mm'] is None
    r[7,3]+=4
    r[7,4]-=5
    a = compare(r,t,uv,z)
    assert a['edges']==a['paired']==2
    assert a['events'][0]['return_within_one']
    assert a['jump']['peak_mm']['max']==0
    assert compare(r,t+10**10,uv,z)['paired']==0
    r[7,0]+=2
    assert compare(r,t,uv,z)['edges']==0


def test_geometry():
    k=np.array([[360.,0,320],[0,360,180],[0,0,1]])
    d=np.zeros(5)
    assert np.allclose(xyz([[320,180],[332,180]],720,k,d),[[0,0,720],[24,0,720]])
    assert Tracker().track(np.zeros((360,640),np.uint8),None,k,d) is None


def test_visual_order_and_workspace():
    import pytest
    from deployment.local.analyze_phase12_drift import rig
    from deployment.local.phase15_suite import preview_suite,visual_cases
    tr=rig()
    p=np.array([487,786,11,187,498,489])
    req={"kind":"taskspace","suite":["E1","E2","E3","E4a","E4b","E5"],"rate":22,"continuous":True,"region":{"arm_pulse":[[479,533],[669,795],[7,56],[171,282],[490,510]],"xyz_mm":[[105,178],[-14,21],[165,197]]}}
    paths,cases=preview_suite(tr,p,req)
    assert list(paths)==list(visual_cases())
    assert all(c["OFFLINE_IK_PASS"] and c["spec"]["mode"]=="full_pose" for c in cases.values())
    assert paths["E1"][0]["pulse"][2]>p[2]
    with pytest.raises(ValueError):
        preview_suite(tr,p,dict(req,suite=["E5"]))
    with pytest.raises(ValueError):
        preview_suite(tr,p,dict(req,suite=list(reversed(req["suite"]))))
    req['region']['xyz_mm'][0][1]=137
    with pytest.raises(ValueError):
        preview_suite(tr,p,req)


def test_bootstrap_latest_then_no_skip(monkeypatch):
    from types import SimpleNamespace
    from deployment.local import phase15_feedback as fb
    import time
    import sys
    monkeypatch.setitem(sys.modules,"rclpy",SimpleNamespace())
    pub=SimpleNamespace(node_namespace="/",node_name="ros_robot_controller")
    s=object.__new__(fb.Stream)
    s.node=SimpleNamespace(get_publishers_info_by_topic=lambda _: [pub])
    s.status_time=time.monotonic_ns()
    s.last=None
    s.raw={i:i for i in [1,2,3]}
    s.state=dict(s.raw)
    monkeypatch.setattr(fb,"pair",lambda r,d,now,prev:[r,d,now])
    assert s.next(timeout=5)[0]==3
    s.raw={4:4,5:5}
    s.state=dict(s.raw)
    assert s.next(timeout=5)[0]==4


def test_dynamic_incomplete():
    from deployment.local.analyze_phase16_dynamic import compare as dynamic
    row=dict(pulse=[1]*5,start=[2]*6,ik_error=[0,0],rounded_error=[0,0])
    log=[dict(event="validated",stage="E1",plan=row),
         dict(event="published",sent_ns=1000),dict(event="failure")]
    assert dynamic(None,[],log)[0]["accepted"] is None
    log.insert(2,dict(event="accepted_segment",mono_ns=2000))
    assert dynamic(None,[],log)[0]["after"] is None


def test_reboot_tracker_explicit_layout():
    import pytest
    with pytest.raises(ValueError):
        Tracker("auto")
    assert Tracker().center.tolist()==[255.,127.,1.]
    after=Tracker("reboot")
    assert after.center.tolist()==[264.,125.,1.]
    assert after.track(np.zeros((360,640),np.uint8),None,np.eye(3),np.zeros(5)) is None
