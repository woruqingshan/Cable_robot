"""Shared R3-C experiment adapters; no alternative FK or IK implementation."""
from pathlib import Path
from hashlib import sha256
import json,sys,xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"workspace_analysis/src"))
from workspace_analysis.robot.model import model_from_xml
from workspace_analysis.geometry.se3 import validate_transform


def augment_synthetic_tool(base,config):
    if config["calibration_status"]!="SYNTHETIC_UNCALIBRATED":raise ValueError("synthetic tool provenance required")
    tool=validate_transform(config["tool"]["T_ee_tcp"])
    size=np.asarray(config["tool"]["box_size_m"],dtype=float)
    if size.shape!=(3,) or np.any(size<=0) or not np.isfinite(size).all():raise ValueError("invalid tool dimensions")
    if not np.allclose(tool[:3,:3],np.eye(3)) or not np.allclose(tool[:3,3],[0,0,size[2]]):
        raise ValueError("this fixture only supports a declared axial plug tip")
    root=ET.fromstring(base.urdf_xml);old=[ET.tostring(e) for e in root]
    link=ET.SubElement(root,"link",name="r3c_synthetic_plug")
    for kind in ["visual","collision"]:
        e=ET.SubElement(link,kind);g=ET.SubElement(e,"geometry");ET.SubElement(g,"box",size=" ".join(map(str,size)))
        if kind=="visual":
            m=ET.SubElement(e,"material",name="r3c_synthetic_purple");ET.SubElement(m,"color",rgba="0.7 0.2 0.9 1")
    joint=ET.SubElement(root,"joint",name="r3c_synthetic_plug_mount",type="fixed")
    ET.SubElement(joint,"parent",link=base.ee_frame);ET.SubElement(joint,"child",link="r3c_synthetic_plug")
    ET.SubElement(joint,"origin",xyz=f"0 0 {size[2]/2}",rpy="0 0 0")
    assert [ET.tostring(e) for e in list(root)[:-2]]==old,"original vendor elements changed"
    xml=ET.tostring(root,encoding="unicode")
    model=model_from_xml(xml,base_frame=base.base_frame,ee_frame=base.ee_frame,joint_order=base.joint_order,
        auxiliary_positions=base.auxiliary_positions,source_path="SYNTHETIC_EXTENSION_of_verified_vendor_model",
        source_hashes=base.source_hashes,xacro_environment=base.xacro_environment)
    return model,tool,dict(status="SYNTHETIC_UNCALIBRATED",source_model_sha256=base.metadata()["expanded_urdf_sha256"],
        extended_model_sha256=model.metadata()["expanded_urdf_sha256"],original_vendor_elements_unchanged=True,
        T_ee_tcp=tool.tolist(),box_size_m=size.tolist(),source="explicit research fixture, not measured RJ45")


def plain(value):
    if isinstance(value,np.ndarray):return value.tolist()
    if isinstance(value,dict):return {k:plain(v) for k,v in value.items()}
    if isinstance(value,(tuple,list)):return [plain(v) for v in value]
    return value
