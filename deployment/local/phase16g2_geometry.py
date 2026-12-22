"""KDL segment origins and conditional visibility, never collision clearance."""
import numpy as np
import PyKDL as kdl


def links(tr, pulse):
    fk = tr.ik.fk
    joints = kdl.JntArray(5)
    for n, v in enumerate(tr.q(pulse)):
        joints[n] = v
    out = {}
    for n, spec in enumerate(fk.model.chain, 1):
        frame = kdl.Frame()
        if fk._solver.JntToCart(joints, frame, n) < 0:
            raise ValueError("KDL segment")
        out[spec.child] = np.array([frame.p[i] for i in range(3)])*1000
        if spec.child == "link4":
            out["R4"] = np.array([[frame.M[i,j] for j in range(3)] for i in range(3)])
    if not np.allclose(out["end_effector_link"], tr.fk(pulse)[:3,3]*1000):
        raise ValueError("unexpected TCP")
    return out


def visibility(tr, start, end, calibration, k, xyz, offset_mm):
    """Bound rigid anchor displacement with unknown offset direction and extrinsics.

    offset_mm is a sensitivity assumption, not a measured housing dimension.
    Pixel upper bound is pinhole, ignoring residual distortion.
    """
    a,b = (links(tr, p) for p in (start, end))
    dr = b["R4"]-a["R4"]
    delta = b["link4"]-a["link4"] + dr @ (1000*np.asarray(calibration)[:3,3])
    radius = np.linalg.norm(delta)
    spread = np.linalg.norm(dr,2)*offset_mm
    upper = radius+spread
    x,y,z = xyz
    if z <= upper:
        raise ValueError("invalid projection depth")
    f = max(k[0],k[4])
    px = f*np.sqrt(1+(x*x+y*y)/z**2)*upper/(z-upper)
    return dict(tcp_delta_mm=(b["end_effector_link"]-a["end_effector_link"]).tolist(),
                camera_center_delta_mm=delta.tolist(), center_mm=float(radius),
                assumed_offset_bound_mm=offset_mm, anchor_mm=[max(0.,radius-spread),upper],
                pinhole_px=[0.,px], depth_delta_mm=[-upper,upper])


def sweep(tr, start, target):
    """Origin AABBs at command resolution. Include independent offset of each segment."""
    samples = [links(tr,p) for p in np.rint(np.linspace(start[:5],target,
               max(21,1+int(max(abs(np.subtract(start[:5],target))))))).astype(int)]
    result = {}
    for name in samples[0]:
        if name == "R4":
            continue
        points = np.array([s[name] for s in samples])
        result[name] = dict(bounds_mm=np.stack([points.min(0),points.max(0)]).T.tolist(),
                            max_displacement_mm=float(np.linalg.norm(points-points[0],axis=1).max()))
    return result


def body_bounds(tr, start, target, *, samples=None):
    """Nominal visual mesh boxes of the five-axis chain, excluding auxiliary joints."""
    from xml.etree import ElementTree as ET
    from pathlib import Path
    from scipy.spatial.transform import Rotation
    from ament_index_python.packages import get_package_share_directory
    from workspace_analysis.collision.assets import read_stl
    fk = tr.ik.fk
    xml = ET.fromstring(fk.model.urdf_xml)
    root = Path(get_package_share_directory("jetrover_description"))
    meshes = {}
    for spec in fk.model.chain:
        link = xml.find(f"./link[@name='{spec.child}']")
        for idx,v in enumerate(link.findall('visual')):
            m = v.find('geometry/mesh')
            if m is None:
                continue
            path = root / m.get('filename').split('jetrover_description/')[1]
            vertices,_,sha = read_stl(path)
            origin = v.find('origin')
            vertices *= np.fromstring(m.get('scale','1 1 1'),sep=' ')
            if origin is not None:
                vertices = Rotation.from_euler('xyz',np.fromstring(
                    origin.get('rpy','0 0 0'),sep=' ')).apply(vertices)
                vertices += np.fromstring(origin.get('xyz','0 0 0'),sep=' ')
            meshes[spec.child,idx] = vertices*1000,sha
    boxes = {}
    for p in (np.rint(np.linspace(start[:5],target,21)).astype(int) if samples is None else samples):
        joints = kdl.JntArray(5)
        for j,v in enumerate(tr.q(p)):
            joints[j] = v
        for n,spec in enumerate(fk.model.chain,1):
            frame = kdl.Frame()
            if fk._solver.JntToCart(joints, frame, n)<0:
                raise ValueError("FK")
            for (name,index),(vertices,sha) in meshes.items():
                if name != spec.child:
                    continue
                r = np.array([[frame.M[i,j] for j in range(3)] for i in range(3)])
                pts = vertices@r.T + 1000*np.array([frame.p[i] for i in range(3)])
                boxes.setdefault(f"{name}/{index}",[]).extend([pts.min(0),pts.max(0)])
    return {name:np.array([np.min(v,0),np.max(v,0)]).T.tolist() for name,v in boxes.items()}
