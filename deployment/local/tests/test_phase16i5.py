import pytest
import numpy as np
from deployment.local.phase16g3_joint import specs,relative

def test_fixed():
    req=dict(kind='tag_joint',suite=['J3'],rate=22,continuous=True,strokes={'J3':[3,281,5,'absolute']})
    assert specs(req)['J3'][1]==281
    for bad in [[10,500,3,'absolute'],[3,281,5,'other'],[3,900,2],[3,50,2]]:
        req['strokes']['J3']=bad
        with pytest.raises(ValueError):specs(req)

def test_limits():
    class Tr:rate=22
    for q in (281,230,340):
        with pytest.raises(ValueError):relative(Tr(),np.array([527,653,q,232,498,489]),[3,281,5,'absolute'],{})

def test_camera_startup_requires_three_new_frames():
    from deployment.local.phase16_vision import ready_optics
    stream=iter([1,2,None,3,3,4,5])
    def read():
        stamp=next(stream)
        if stamp is None:raise ValueError('no fresh tag')
        return {'t':stamp}
    r=ready_optics(read)
    assert r['t']==5 and r['startup_gaps']==1
    with pytest.raises(ValueError,match='poor Tag pose'):
        ready_optics(lambda: (_ for _ in ()).throw(ValueError('poor Tag pose')))


def test_fixed_and_ratio():
    from deployment.local.phase16i5_analysis import fit
    assert fit([30,50],[22,42])['fixed']['rmse']==0
    assert fit([30,50],[24,40])['proportional']['rmse']==0


def test_stop_is_not_completion():
    from deployment.local.phase16i5_analysis import segments
    events=[dict(event=k) for k in ('dispatch_intent','published','optical_end',
            'dispatch_intent','published','settled','failure','dispatch_intent')]
    assert [a[-1]['event'] for a in segments(events)]==['optical_end','failure']


def test_endpoint_audit():
    from deployment.local.phase16i_analysis import endpoint
    tag=dict(id=0,front=True,ambiguous=False,rms_px=.1,edges_px=[40]*4,T_camera_tag=np.eye(4))
    frames=[dict(tag=[dict(tag)]) for _ in range(16)]
    frames.extend([dict(tag=[]),dict(tag=[dict(tag,ambiguous=True)])])
    mask=[]
    assert endpoint(frames,mask)[2]==[18,17,16]
    assert mask.count('kept')==16
