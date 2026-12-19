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
