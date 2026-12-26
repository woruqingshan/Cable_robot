"""Offline reference fixture. No hardware, ROS or execution permission."""
from pathlib import Path
from hashlib import sha256
from types import SimpleNamespace
from functools import lru_cache
import xml.etree.ElementTree as ET
import numpy as np
from reference_fk import reference_fk
from deployment.local.phase1_adapter import ArmMap, NAMES
from deployment.local.phase1_trajectory import Trajectory
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK


def reference_rig(urdf, servo):
    data = Path(urdf).read_bytes()
    root = ET.fromstring(data)
    limits = [root.find(f"joint[@name='{name}']/limit") for name in NAMES]
    model = SimpleNamespace(
        joint_order=NAMES, validate_q=np.asarray,
        limits=np.array([[float(j.get(k)) for k in ('lower','upper')] for j in limits]),
        metadata=lambda: dict(expanded_urdf_sha256=sha256(data).hexdigest()))
    adapter = ArmMap(model, servo, [[0,1000]]*5)

    @lru_cache(maxsize=4096)
    def fk(q):
        return reference_fk(data, q, base_frame='base_link',
                            ee_frame='end_effector_link', joint_order=NAMES)
    return Trajectory(adapter, ReferencePoseIK(model, fk=lambda q: fk(tuple(q))), 1)
