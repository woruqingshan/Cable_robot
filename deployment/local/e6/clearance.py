"""Nominal URDF screen. Cannot certify unknown camera, cables, furniture or braking."""
from hashlib import sha256
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from .settings import check as require


# Additional unit axes in the vertical plane of the chassis. Each projection
# gap is a lower bound on Euclidean separation, including for oblique links.
_angles = np.pi * np.array([1, 2, 3, 5, 6, 7]) / 8
_axes = np.stack([np.cos(_angles), np.zeros_like(_angles), np.sin(_angles)])


def refine(gap, vertices, fixed, margin, indices=None):
    """Tighten only ambiguous triangle bounds. Never discard a triangle."""
    near = np.flatnonzero(gap <= margin)
    if near.size:
        m = vertices @ _axes
        f = fixed[near if indices is None else indices[near]] @ _axes
        extra = np.maximum(f.min(1) - m.max(0), m.min(0) - f.max(1))
        gap[near] = np.maximum(gap[near], extra.max(1) - 1e-8)
    return int(near.size)


# Binary STL visual, in source order, before scaling or FK. The five connected
# pieces of the inclined display assembly occupy faces [5533,7346). The other
# twelve components include the enclosure, its top plate and the lower bracket.
_BLACK_VERTICES_SHA256 = "f760c2e8384374efe269512c6ef4303972c0a388d192861e3d43353282443693"


def black_shell(vertices, profile):
    require(profile in ("stock", "no-screen"), "unknown chassis profile")
    if profile == "stock":
        return vertices
    digest = sha256(np.asarray(vertices, dtype="<f4").tobytes()).hexdigest()
    require(vertices.shape == (7346*3, 3) and digest == _BLACK_VERTICES_SHA256,
            "no-screen requires the verified black shell STL, got "+digest)
    return vertices[:5533*3]


class Chassis:
    def __init__(self,tr,profile="stock"):
        from ament_index_python.packages import get_package_share_directory
        from workspace_analysis.collision.assets import read_stl
        self.tr=tr
        self.profile=profile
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
                    raw=read_stl(path)[0]
                    if name=="back_shell_black_link":
                        raw=black_shell(raw,profile)
                    v=raw*np.fromstring(m.get("scale","1 1 1"),sep=" ")*1000
                    R,p=transform(visual.find("origin"))
                    rows.append(v@R.T+p)
            return np.vstack(rows)

        fixed=[]
        self.parts=("back_shell_black_link","back_shell_green_link","lidar_link")
        for name in self.parts:
            joint=next(j for j in xml.findall("joint") if j.find("child").get("link")==name)
            require(joint.find("parent").get("link")=="base_link","changed chassis")
            R,p=transform(joint.find("origin"))
            fixed.append(vertices(name)@R.T+p)
        triangles=np.vstack(fixed).reshape(-1,3,3)
        self.fixed=triangles
        self.ends=np.cumsum([len(v)//3 for v in fixed])
        self.evidence=dict(chassis_profile=profile,
                           triangles={key:len(v)//3 for key,v in zip(self.parts,fixed)},
                           black_top_mm=float(fixed[0][:,2].max()))
        self.low=np.asfortranarray(triangles.min(1))
        self.high=np.asfortranarray(triangles.max(1))
        self.moving={}
        for name in ("link2","link3","link4","servo_link2","link5"):
            v=vertices(name)
            # Hull vertices retain all extrema of each rigid mesh.
            from scipy.spatial import ConvexHull
            triangles=v.reshape(-1,3,3)
            bins=np.floor(triangles[:,:,2].mean(1)/15)
            self.moving[name]=[(v[ConvexHull(v).vertices],None)]
            for key in np.unique(bins):
                points=np.unique(triangles[bins==key].reshape(-1,3),axis=0)
                self.moving[name].append((points,key))

    def review(self,start,target,margin):
        import PyKDL as kdl
        fk=self.tr.ik.fk
        n=int(max(abs(target[:5]-start[:5])))
        q=kdl.JntArray(5)
        minimum={}
        coarse={}
        limiting=None
        refinements=0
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
                # A sub-box cannot be closer than the parent box. Keep all
                # triangles tied for either the coarse or refined minimum.
                low,high=self.low,self.high
                indices=None
                for vertices,key in self.moving[name]:
                    v=vertices@R.T+offset
                    lo,hi=v.min(0),v.max(0)
                    # Refine close links with smaller boxes enclosing complete triangles.
                    gap=np.maximum(low[:,0]-hi[0],lo[0]-high[:,0])
                    for j in (1,2):
                        gap=np.maximum(gap,np.maximum(low[:,j]-hi[j],lo[j]-high[:,j]))
                    bound=float(gap.min())
                    if key is None and bound<=margin:
                        parent=gap
                        continue
                    if key is not None and indices is None:
                        # First slice supplies an upper bound for this minimum.
                        # Subsequent slices can skip provably distant triangles.
                        if name in minimum:
                            indices=np.flatnonzero(parent<=max(margin,minimum[name])+1e-8)
                            low,high=self.low[indices],self.high[indices]
                            gap=gap[indices]
                            bound=float(gap.min())
                    coarse[name]=min(coarse.get(name,float("inf")),bound)
                    if bound<=margin:
                        refinements+=refine(gap,v,self.fixed,margin,indices)
                    index=int(gap.argmin())
                    bound=float(gap[index])
                    require(np.isfinite(bound),"invalid separation")
                    if limiting is None or bound<limiting["bound_mm"]:
                        if indices is not None:
                            index=indices[index]
                        part=self.parts[np.searchsorted(self.ends,index,side="right")]
                        limiting=dict(link=name,part=part,pulse=sample.tolist(),bound_mm=bound)
                    minimum[name]=min(minimum.get(name,float("inf")),bound)
                    if key is None:
                        break
        require(set(minimum)==set(self.moving),"missing chassis review link")
        return dict(chassis_profile=self.profile,minimum_mm=minimum,clear=bool(min(minimum.values())>margin),margin_mm=margin,
                    aabb_mm=coarse,limiting_bound=limiting,refined_pairs=refinements)
