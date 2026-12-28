import numpy as np
import pytest
from deployment.local.phase16i6 import specs
from deployment.local.phase16i6_analysis import distance_line,repeat


def schedule(mm,ref=None):
    return dict(kind='tag_cartesian',rate=22,continuous=True,suite=['A'],
                strokes={'A':dict(mm=mm,seconds=2,reference=ref)})


def test_frozen_origin():
    assert specs(schedule([10,0,0]))
    assert specs(schedule([0,0,0],[546,653,253,232,498,489]))
    with pytest.raises(ValueError):
        specs(schedule([0,0,0]))


@pytest.mark.parametrize('v',[[0,10,0],[40,0,0],[10,0,1],[10.,0,0]])
def test_unreviewed_direction(v):
    with pytest.raises(ValueError):
        specs(schedule(v))


def test_orthogonal_error():
    assert distance_line([[2,3,4]],np.zeros(3),np.array([10,0,0]))==[5,5,5]
    assert distance_line([],np.zeros(3),np.zeros(3)) is None


def test_endpoint_scatter():
    s=repeat([dict(tag1=[x,0,0],R1=np.eye(3)) for x in (1,3,5)])
    assert s['max_pair']==4 and s['sd'][0]==2
    assert np.isclose(s['rms'],np.sqrt(8/3))
