import json
from pathlib import Path
import cv2 as cv
import numpy as np
import pytest
from deployment.local.phase16h_tag import Tags,mount
from deployment.local.phase18 import libero_state,normalize

ROOT=Path('docs/real_operation/experiments/phase16h_20261222')


def simulate():
    info=json.loads((ROOT/'intrinsics.json').read_text())
    results=[]
    for mm in (10,15,20,30,50):
        a=mm/2000
        tags=Tags(info['k'],info['d'],{0:2*a})
        for z in (.30,.45,.60):
            for mode in ('normal','tilt','dim','blur','covered','wrong','recover'):
                marker=cv.aruco.generateImageMarker(tags.dictionary,int(mode=='wrong'),160)
                obj=np.array([[-a,a,0],[a,a,0],[a,-a,0],[-a,-a,0]])
                r=np.array([2.6,.35,.2]) if mode=='tilt' else np.array([3.09,.04,.01])
                dst=cv.projectPoints(obj,r,np.array([0.,0.,z]),tags.k,tags.d)[0]
                h=cv.getPerspectiveTransform(np.float32([[0,0],[159,0],[159,159],[0,159]]),dst.astype('float32'))
                gray=cv.warpPerspective(marker,h,(640,360),borderValue=255)
                if mode=='dim': gray=gray//3
                if mode=='blur': gray=cv.GaussianBlur(gray,(5,5),1.2)
                if mode=='covered': gray[:,:324]=255
                out,_=tags.frame(cv.cvtColor(gray,cv.COLOR_GRAY2RGB),len(results)+1,
                                 np.full_like(gray,z*1000,dtype=np.uint16))
                results.append(dict(mm=mm,z=z,mode=mode,px=tags.k[0,0]*2*a/z,
                                    found=bool(out),dz=out[0]['depth_residual_mm'] if out else None))
    return results


def test_tag():
    rows=simulate()
    assert not any(x['found'] for x in rows if x['mode'] in ('wrong','covered'))
    assert all(x['found'] and abs(x['dz'])<25 for x in rows if x['mm']==30 and
               x['z']==.30 and x['mode'] in ('normal','recover'))


def test_alignment():
    t=np.eye(4)
    t[0,3]=.02
    assert mount(np.eye(4),t)[0,3]==-.02
    with pytest.raises(ValueError):
        mount(t,None)
    out=libero_state(dict(nominal_fk=t),np.eye(4),t,[.01,-.01])
    assert np.allclose(out,[.04,0,0,0,0,0,.01,-.01])
    assert normalize(out,-np.ones(8),np.ones(8)).shape==(32,)
    with pytest.raises(ValueError):
        libero_state(dict(nominal_fk=t),None,t,[0,0])


if __name__=='__main__':
    print(json.dumps(simulate(),indent=1))
