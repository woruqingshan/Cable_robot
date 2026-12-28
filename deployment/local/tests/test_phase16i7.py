import numpy as np
import pytest
from types import SimpleNamespace
from deployment.local.phase16i7_static import pair,rgb
from deployment.local.phase16i7 import summary


def test_pair():
    frames={'wrist':(10,3,None),'environment':(11,4,None)}
    assert pair(frames,[0,12,15],{})
    assert not pair(frames,[0,12,15],{'wrist':3})
    assert not pair(frames,[0,12,50000011],{})
    assert not pair(frames,[0,8,9],{})
    assert not pair({},[0,12,15],{})


def test_color():
    a=SimpleNamespace(data=bytes([3,2,1,0]),encoding='bgr8',height=1,width=1,step=4)
    assert rgb(a).tolist()==[[[1,2,3]]]
    a.encoding='mono8'
    with pytest.raises(ValueError):
        rgb(a)


def test_statistics():
    a=dict(complete=True,gap_count=0,cmd=[10,0,0],reference_pulses=None,duration=2,
           lengths=[10,9,8,11],base_error_mm=3,tag_deg=1,noise95=.7)
    x=summary([a,dict(a,complete=False),dict(a,reference_pulses=[500]*6),
               dict(a,gap_count=1),dict(a,duration=4),dict(a,cmd=[0,0,-10])])
    assert x['+X']['n']==1 and x['+X']['tag_error_mm']['sd'] is None
    assert x['-Z']['tag_error_mm']['mae']==1
    y=summary([a,dict(a,lengths=[10,8,7,9])])['+X']['tag_error_mm']
    assert y['rmse']==1 and y['mean']==0 and np.isclose(y['sd'],np.sqrt(2))


def test_i7_does_not_read_stationary_files(tmp_path):
    from deployment.local.phase16i7 import request
    from deployment.local.phase1_batch import stationary_evidence
    from deployment.local.phase15_stationary import diagnose
    req=request('plus','+X',{})
    assert stationary_evidence(req,tmp_path) is None
    path=tmp_path/'health.json'
    path.write_text('deliberately invalid')
    assert stationary_evidence(req,tmp_path) is None
    assert stationary_evidence(dict(req,kind='tag_cartesian'),tmp_path)==path
    assert not diagnose(np.full((30,6),500))['reasons']
    req['strokes']['plus']['reference']=[500]*6
    with pytest.raises(ValueError):
        stationary_evidence(req,tmp_path)


def test_stale_feedback_blocks_dispatch():
    from deployment.local.phase1_supervised import execute_segment
    from deployment.local.phase1_adapter import URDF
    start=np.full(6,500)
    target=start[:5]+1
    row=dict(start=start.tolist(),target_rad=[0]*5,pulse=target.tolist(),urdf=URDF,duration_s=2)
    with pytest.raises(ValueError,match='stale start'):
        execute_segment(None,SimpleNamespace(encode=lambda *a,**kw:[target]),
                        row,[[0,1000]]*5,start,0,None,lambda:None,None)


def test_residual_and_vision_are_separate():
    from deployment.local.phase1_trajectory import classify
    from deployment.local.phase16i7 import quality
    v=classify(np.array([510]*5),np.array([505]*6),np.array([500]*6),[.003,.01])
    assert v['state']=='TASK_SPACE_ACCEPTED' and not v['joint_reached']
    r=dict(frames=[[30,29,24]]*2,complete=True,gap_count=0,dynamic_count=[29,30],gap_ms=130)
    assert quality(r)=='endpoints_only' and r['complete']
    assert quality(dict(r,gap_count=1))=='insufficient'


def test_dispatch_buffer(tmp_path, monkeypatch):
    import json
    from deployment.local import phase16i_gate as gate
    monkeypatch.setenv("TAG_RUN", str(tmp_path))
    monkeypatch.setattr(gate.time, "monotonic_ns", lambda: 500000000)
    tag = dict(id=0, front=True, ambiguous=False, rms_px=.2, edges_px=[25]*4)
    (tmp_path/"live.json").write_text(json.dumps(dict(t=490000000, tag=[])))
    log = tmp_path/"tag.jsonl"
    good = json.dumps(dict(t=400000000, tag=[tag]))+"\n"
    log.write_text(good)
    assert gate.dispatch_checkpoint()["newer_misses"] == 1
    log.write_text(good + json.dumps(dict(t=450000000, tag=[dict(tag,id=1)]))+"\n")
    with pytest.raises(ValueError, match="poor Tag"):
        gate.dispatch_checkpoint()
    log.write_text(json.dumps(dict(t=200000000, tag=[tag]))+"\n")
    with pytest.raises(ValueError, match="no fresh"):
        gate.dispatch_checkpoint()


def test_finite_matrix_and_fixed_goals():
    from deployment.local.phase16i7_batch import matrix, make_request, matches
    from deployment.local.phase16i7 import checked_request
    rows = matrix()
    assert len(set(r["label"] for r in rows)) == len(rows) == 60
    p = [504,653,231,227,498,489]
    for i, item in enumerate(rows):
        req = make_request(item,p)
        checked_request(req)
        stroke = req["strokes"][item["label"]]
        assert stroke["seconds"] == (4 if item["group"]=="D" else 2)
        if item["group"]=="E":
            assert stroke["reference"]==p and stroke["mm"]==[0 if i%2 else 10,0,0]
        else:
            assert stroke["reference"] is None
            assert sum(stroke["mm"])==item["distance"]*(-1 if i%2 else 1)
    assert matches(dict(mm=2,pulse=2,deg=1))
    assert not matches(dict(mm=2.01,pulse=2,deg=1))


def test_previous_feedback_without_vision(tmp_path):
    import json
    import os
    from deployment.local.phase16i7_batch import previous_endpoint
    for i, name in enumerate(["C01p","C01m"]):
        (tmp_path/name).mkdir()
        log=tmp_path/name/"events.jsonl"
        log.write_text(json.dumps(dict(event="settled",mono_ns=0))+"\n")
        os.utime(log,(100+i,100+i))
    (tmp_path/"probe").write_text("".join(json.dumps([0,i,0,i*100000000]+[501]*6)+"\n"
                                         for i in range(6,19)))
    rows=[dict(label=name,settled=True,published=1) for name in ["C01m","C01p"]]
    rows[1]["end"]=[490]*6
    assert previous_endpoint(tmp_path,rows).tolist()==[501]*6
