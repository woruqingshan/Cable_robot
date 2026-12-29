"""Nominal URDF screen. Cannot certify unknown camera, cables, furniture or braking."""
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from deployment.local.phase1_supervised import require


class Chassis:
    def __init__(self,tr):
        from ament_index_python.packages import get_package_share_directory
        from workspace_analysis.collision.assets import read_stl
        self.tr=tr
        xml=ET.fromstring(tr.ik.fk.model.urdf_xml)
        base=Path(get_package_share_directory("jetrover_description"))

        def transform(a):
            return (Rotation.from_euler("xyz",np.fromstring(a.get("rpy","0 0 0"),sep=" ")).as_matrix(),
                    np.fromstring(a.get("xyz","0 0 0"),sep=" ")*1000) if a is not None else (np.eye(3),np.zeros(3))

        def vertices(name):
            rows=[]
            for visual in xml.findall(f"./link[@name='{name}']/visual"):
                m=visual.find("geometry/mesh")
                if m is not None:
                    path=base/m.get("filename").split("jetrover_description/")[1]
                    v=read_stl(path)[0]*np.fromstring(m.get("scale","1 1 1"),sep=" ")*1000
                    R,p=transform(visual.find("origin"))
                    rows.append(v@R.T+p)
            return np.vstack(rows)

        fixed=[]
        for name in ("back_shell_black_link","back_shell_green_link","lidar_link"):
            joint=next(j for j in xml.findall("joint") if j.find("child").get("link")==name)
            require(joint.find("parent").get("link")=="base_link","changed chassis")
            R,p=transform(joint.find("origin"))
            fixed.append(vertices(name)@R.T+p)
        triangles=np.vstack(fixed).reshape(-1,3,3)
        self.low=triangles.min(1)
        self.high=triangles.max(1)
        self.moving={}
        for name in ("link2","link3","link4","servo_link2","link5"):
            v=vertices(name)
            # Hull vertices retain all extrema of each rigid mesh.
            from scipy.spatial import ConvexHull
            triangles=v.reshape(-1,3,3)
            bins=np.floor(triangles[:,:,2].mean(1)/15)
            self.moving[name]=[(v[ConvexHull(v).vertices],None)]
            for key in np.unique(bins):
                self.moving[name].append((triangles[bins==key].reshape(-1,3),key))

    def review(self,start,target,margin):
        import PyKDL as kdl
        fk=self.tr.ik.fk
        n=int(max(abs(target[:5]-start[:5])))
        q=kdl.JntArray(5)
        minimum={}
        for sample in np.rint(np.linspace(start[:5],target[:5],n+1)).astype(int):
            for i,v in enumerate(self.tr.q(sample)):
                q[i]=v
            for i,spec in enumerate(fk.model.chain,1):
                name=spec.child
                if name not in self.moving:
                    continue
                f=kdl.Frame()
                require(fk._solver.JntToCart(q,f,i)>=0,"link FK")
                R=np.array([[f.M[j,k] for k in range(3)] for j in range(3)])
                offset=np.array([f.p[j] for j in range(3)])*1000
                for vertices,key in self.moving[name]:
                    v=vertices@R.T+offset
                    lo,hi=v.min(0),v.max(0)
                    # Refine close links with smaller boxes enclosing complete triangles.
                    gap=np.maximum(self.low[:,0]-hi[0],lo[0]-self.high[:,0])
                    for j in (1,2):
                        gap=np.maximum(gap,np.maximum(self.low[:,j]-hi[j],lo[j]-self.high[:,j]))
                    bound=float(gap.min())
                    if key is None and bound<=margin:
                        continue
                    minimum[name]=min(minimum.get(name,float("inf")),bound)
                    if key is None:
                        break
        return dict(minimum_mm=minimum,clear=bool(min(minimum.values())>margin),margin_mm=margin)
