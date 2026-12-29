"""Fit measured board pose in base. No ROS or motion. Coordinates in mm, RGB raw pixels."""
from pathlib import Path
import json
import sys
import cv2
import numpy as np
import yaml


def solve(image,measurement):
    K=np.array(measurement["K"],float).reshape(3,3)
    D=np.array(measurement["D"],float)
    if list(image.shape[:2])!=measurement["height_width"]:
        raise ValueError("CameraInfo/image mismatch")
    ok,points=cv2.findChessboardCornersSB(image,(9,6))
    if not ok:
        raise ValueError("missing complete 9x6 board")
    grid=points.reshape(6,9,2)
    if measurement["reverse_rows"]:
        grid=grid[::-1]
    if measurement["reverse_cols"]:
        grid=grid[:,::-1]
    points=np.ascontiguousarray(grid.reshape(-1,2),dtype=float)
    a,b,c=np.array(measurement["corners_base_mm"],float)
    x=(b-a)/np.linalg.norm(b-a)
    z=np.cross(x,c-a)
    z/=np.linalg.norm(z)
    T=np.eye(4)
    T[:3,:3]=np.stack([x,np.cross(z,x),z],axis=1)
    T[:3,3]=a
    board=np.array([[24.*i,24.*j,0.] for j in range(6) for i in range(9)])
    n,rs,ts,_=cv2.solvePnPGeneric(board,points,K,D,flags=cv2.SOLVEPNP_IPPE)
    results=[]
    for r,t in zip(rs,ts):
        M=np.eye(4)
        M[:3,:3]=cv2.Rodrigues(r)[0]
        M[:3,3]=t.ravel()
        if np.min((board@M[:3,:3].T+t.ravel())[:,2])<=0:
            continue
        base=T@np.linalg.inv(M)
        inv=np.linalg.inv(base)
        def err(X,uv):
            pred=cv2.projectPoints(X,cv2.Rodrigues(inv[:3,:3])[0],inv[:3,3],K,D)[0].reshape(-1,2)
            return np.linalg.norm(pred-uv,axis=1)
        valid=np.asarray(measurement["independent_xyzuv"],float).reshape(-1,5)
        if not len(valid):
            raise ValueError("need independent check points")
        training=err(board@T[:3,:3].T+a,points)
        check=err(valid[:,:3].copy(),valid[:,3:])
        base[:3,3]/=1000
        results.append(dict(base_from_environment_optical=base.tolist(),
            reprojection_rms_px=float(np.sqrt(np.mean(training**2))),independent_px=check.tolist()))
    return dict(status="candidates_only",measured_edges_mm=[float(np.linalg.norm(v-a)) for v in (b,c)],solutions=results)


if __name__=="__main__":
    print(json.dumps(solve(cv2.imread(sys.argv[1],0),yaml.safe_load(Path(sys.argv[2]).read_text())),indent=2))
