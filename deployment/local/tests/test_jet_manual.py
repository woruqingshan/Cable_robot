import time
from types import SimpleNamespace as Obj

import numpy as np
import pytest
from deployment.local import jet_manual as m

P=np.array([505,764,15,221,498,489])


@pytest.mark.parametrize('cmd',['SET 1 511','JOG 1+','SETALL 511 764 15 221 498'])
def test_partial(cmd,tmp_path):
    q=m.goal(cmd,P,6,tmp_path)
    assert q.tolist()==[511,764,15,221,498]
    assert P.tolist()==[505,764,15,221,498,489]


@pytest.mark.parametrize('cmd',['JOG G+','SET 10 499','SET 1 0 1 2','SET 2 -1',
    'SETALL 1 2 3','POSE GOTO ../BAD','SET 1 1001','JOG SET 1 512','AUTH'])
def test_rejection(cmd,tmp_path):
    with pytest.raises((ValueError,RuntimeError)):
        m.goal(cmd,P,3,tmp_path)


def test_pose(tmp_path):
    m.goal('POSE SAVE HERE',P,2,tmp_path)
    assert m.goal('POSE SHOW HERE',P,2,tmp_path) is None
    assert np.array_equal(m.goal('POSE GOTO HERE',P+1,2,tmp_path),P[:5])
    with pytest.raises(FileExistsError):
        m.goal('POSE SAVE HERE',P,2,tmp_path)


def test_anchor():
    rows=[[i,0,i,*P] for i in range(3)]
    assert np.array_equal(m.anchor(rows,10),P)
    with pytest.raises(ValueError,match='stale'):
        m.anchor(rows,400000000)
    rows[1][4]+=6
    with pytest.raises(ValueError,match='noisy'):
        m.anchor(rows,10)


def test_conflict(monkeypatch):
    monkeypatch.setattr(m,'active_graph',lambda *a,**kw:None)
    with pytest.raises(ValueError,match='BUSY'):
        m.check_paths(Obj(get_publishers_info_by_topic=lambda _: [1,2]),None)


def test_speed_and_encoding():
    tr=m.rig()
    assert m.plan(tr,P,P[:5]+12,.4)['duration_s']>=12/22
    with pytest.raises(ValueError,match='no change'):
        m.plan(tr,P,P[:5],2)
    row=m.plan(tr,P,P[:5]+2,2)
    assert row['pulse']==[507,766,17,223,500]


@pytest.mark.parametrize('fault',['STOP','feedback','echo','none'])
def test_motion(monkeypatch,tmp_path,fault):
    tr=m.rig()
    q=P[:5].copy()
    q[0]+=6
    row=m.plan(tr,P,q,.3)
    seen=[[],[]]
    calls=[]
    def send(changed,duration):
        calls.append(changed)
        if fault!='echo':
            for buf in seen:
                buf.append(('pulse',list(changed.items()),duration))
    def check():
        if calls and fault=='STOP':
            raise RuntimeError('STOP')
    monkeypatch.setattr(m,'interrupt',check)
    monkeypatch.setattr(m,'check_paths',lambda *_:None)
    monkeypatch.setattr(m,'guard_controller',lambda *_:None)
    def read(prev,log):
        if fault=='feedback':
            raise TimeoutError
        return np.r_[q,P[-1]],prev+100000000
    stream=Obj(last=(1,time.monotonic_ns()),sample=read)
    arm=Obj(move_joint=send,stop_arm=lambda:calls.append('stop'))
    def run():
        m.move(None,arm,stream,tr,P,q,row,None,seen,tmp_path)
    if fault=='none':
        run()
        assert calls==[{1:511}]
    else:
        with pytest.raises((RuntimeError,TimeoutError,ValueError)):
            run()
        assert calls==[{1:511},'stop']


def test_idle_exit(tmp_path,monkeypatch):
    commands=iter(['DUR 1','STEP 2','STOP','Q'])
    monkeypatch.setattr('builtins.input',lambda _:next(commands))
    m.session(None,None,None,[],tmp_path)


def test_duration():
    assert m.duration(223,3)==10.25
    assert m.duration(10,15)==15
    assert m.duration(660,.02)==30
    for d,t in [(661,1),(1,31),(1,float('nan'))]:
        with pytest.raises(ValueError):
            m.duration(d,t)


def test_gripper(tmp_path):
    assert m.goal('SET 10 500',P,5,tmp_path).tolist()==[*P[:5],500]
    with pytest.raises(ValueError):
        m.goal('SET 10 550 1 500',P,5,tmp_path)
