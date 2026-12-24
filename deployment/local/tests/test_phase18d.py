# Component checks use synthetic arrays only.
import numpy as np
from deployment.local.phase18d.stats import diff, summarize


def test_component_separation():
    x=dict(a=np.zeros((10,7)),path=[[1,0,0]])
    a=np.zeros((10,7))
    a[:,6]=2
    r=diff(x,dict(a=a,path=[[0,1,0]]))
    assert r['angle_deg']==90 and r['grip_l1']==20
    assert r['xyz_l2']==r['rot_l2']==0


def test_compares_reject_duplicate():
    import pytest
    row=dict(i=1,seed=7,key='A1')
    with pytest.raises(AssertionError):
        summarize([row]*1410)
