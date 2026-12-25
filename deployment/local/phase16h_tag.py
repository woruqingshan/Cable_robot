"""T_A_B maps B coordinates to A, metres. Overlay returned for live RGB callbacks."""
import cv2 as cv
import numpy as np
from deployment.local.phase18 import rigid

ROLES={0:'housing',1:'fixed_gripper',2:'base',3:'platform',4:'target'}


def mount(camera_tag, parent_tag):
    """Return camera_from_parent using a measured parent_from_tag."""
    return rigid(camera_tag) @ np.linalg.inv(rigid(parent_tag))


class Tags:
    def __init__(self,k,d,lengths,roles=None,family='DICT_APRILTAG_36h11'):
        self.k=np.asarray(k,float).reshape(3,3)
        self.d=np.asarray(d,float)
        self.roles=ROLES if roles is None else roles
        self.lengths=lengths
        if not lengths or any(not np.isfinite(x) or x<=0 for x in lengths.values()):
            raise ValueError('measured edge in metres required')
        params=cv.aruco.DetectorParameters()
        params.cornerRefinementMethod=cv.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize=3
        self.dictionary=cv.aruco.getPredefinedDictionary(getattr(cv.aruco,family))
        self.detector=cv.aruco.ArucoDetector(self.dictionary,params)

    def frame(self,rgb,stamp_ns,depth_mm=None):
        gray=cv.cvtColor(rgb,cv.COLOR_RGB2GRAY)
        if depth_mm is not None and depth_mm.shape!=gray.shape:
            raise ValueError('registered depth required')
        corners,ids,_=self.detector.detectMarkers(gray)
        overlay=rgb.copy()
        out=[]
        if ids is None:
            return out,overlay
        for c,i in zip(corners,ids.flatten()):
            i=int(i)
            if i not in self.lengths or i not in self.roles or np.sum(ids==i)!=1:
                continue
            a=self.lengths[i]/2
            obj=np.array([[-a,a,0],[a,a,0],[a,-a,0],[-a,-a,0]])
            n,rs,ts,errors=cv.solvePnPGeneric(obj,c.reshape(4,2),self.k,self.d,
                                             flags=cv.SOLVEPNP_IPPE_SQUARE)
            if not n or ts[0][2,0]<=0 or not np.isfinite(errors).all():
                continue
            r,t=rs[0],ts[0]
            pose=np.eye(4)
            pose[:3,:3]=cv.Rodrigues(r)[0]
            pose[:3,3]=t.ravel()
            dz=None
            if depth_mm is not None:
                x,y=np.round(c.mean(axis=1)[0]).astype(int)
                z=depth_mm[max(0,y-2):y+3,max(0,x-2):x+3]
                if (z>0).sum()>=13:
                    dz=float(np.median(z[z>0])-1000*t[2,0])
            edges=np.linalg.norm(c[0]-np.roll(c[0],1,axis=0),axis=1)
            zcorners=(obj@pose[:3,:3].T+t.flatten())[:,2]
            if not np.isfinite(pose).all() or min(zcorners)<=0:
                continue
            rms=float(np.sqrt(np.mean(np.sum((cv.projectPoints(obj,r,t,self.k,self.d)[0].reshape(4,2)-c[0])**2,axis=1))))
            ambiguous=bool(n>1 and ts[1][2,0]>0 and errors.ravel()[1]-errors.ravel()[0]<.15)
            out.append(dict(corners=c[0].tolist(),edges_px=edges.tolist(),rms_px=rms,
                            ambiguous=ambiguous,front=bool(pose[:3,2]@t.ravel()<0),id=i,role=self.roles[i],stamp_ns=stamp_ns,T_camera_tag=pose.tolist(),
                            reprojection_px=errors.ravel().tolist(),depth_residual_mm=dz,
                            edge_px=float(np.linalg.norm(c[0,0]-c[0,1]))))
            cv.aruco.drawDetectedMarkers(overlay,[c],np.array([[i]],np.int32))
            cv.drawFrameAxes(overlay,self.k,self.d,r,t,a)
        return out,overlay
