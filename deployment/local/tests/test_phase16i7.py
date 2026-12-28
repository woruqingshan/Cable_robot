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
