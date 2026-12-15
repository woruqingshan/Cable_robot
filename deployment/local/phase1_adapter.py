"""Nominal arm-only conversion. No ROS publisher or serial access."""
from hashlib import sha256
from pathlib import Path
import numpy as np
from cable_robot_vla.hardware_feedback import JointFeedbackConversion

NAMES = tuple(f"joint{i}" for i in range(1, 6))
URDF = "47f65164e846490d5ca99ee4e3c6d88ff0902f9b976f73ac6978b99c10248851"
CONFIG = "d0b7ad3eed5688702988dd0ccacbaea692f67e68cdd37273ab1e277300a26c19"


def matrix(values, cols, *, integer=False):
    raw = np.asarray(values, dtype=object)
    if raw.ndim != 2 or raw.shape[1] != cols or not len(raw):
        raise ValueError("expected nonempty [N,5]")
    kinds = "iu" if integer else "iuf"
    if any(np.asarray(x).ndim or np.asarray(x).dtype.kind not in kinds for x in raw.flat):
        raise ValueError("non-numeric or non-integral channel")
    out = raw.astype(float)
    if not np.isfinite(out).all():
        raise ValueError("nonfinite joint data")
    return out


class ArmMap:
    def __init__(self, model, config, device_limits):
        self.sha = model.metadata()["expanded_urdf_sha256"]
        if self.sha != URDF or tuple(model.joint_order) != NAMES:
            raise ValueError("vendor model/order mismatch")
        if sha256(Path(config).read_bytes()).hexdigest() != CONFIG:
            raise ValueError("vendor configuration changed")
        conv = JointFeedbackConversion.from_vendor_file(config)
        if conv.configuration_sha256 != CONFIG:
            raise ValueError("configuration changed during load")
        rows = [conv.mapping[k] for k in NAMES]
        self.init = np.array([v["init"] for v in rows])
        self.scale = conv.scale * np.array([1 if v["max"] > v["min"] else -1 for v in rows])
        self.limits = np.array(model.limits, copy=True)
        device = matrix(device_limits, 2, integer=True)
        if device.shape != (5, 2) or np.any(device < 0) or np.any(device > 1000):
            raise ValueError("device limits")
        self.low = np.maximum(device[:, 0], [min(r["min"], r["max"]) for r in rows])
        self.high = np.minimum(device[:, 1], [max(r["min"], r["max"]) for r in rows])
        if np.any(self.low >= self.high):
            raise ValueError("empty device range")

    def check_q(self, q):
        if np.any(q < self.limits[:, 0]) or np.any(q > self.limits[:, 1]):
            raise ValueError("URDF limit")
        return q

    def decode(self, pulses):
        p = matrix(pulses, 5, integer=True)
        if np.any(p < self.low) or np.any(p > self.high):
            raise ValueError("device pulse limit")
        return self.check_q((p - self.init) * self.scale)

    def encode(self, trajectory, *, names, units, model_sha, local=None):
        if tuple(names) != NAMES or units != "absolute_rad" or model_sha != self.sha:
            raise ValueError("trajectory identity mismatch")
        q = self.check_q(matrix(trajectory, 5))
        exact = self.init + q / self.scale
        if np.any(exact < self.low) or np.any(exact > self.high):
            raise ValueError("unrounded pulse outside range")
        p = np.rint(exact).astype(int)
        back = self.decode(p)
        if np.any(np.abs(back - q) > np.abs(self.scale)/2 + 1e-12):
            raise ValueError("round trip")
        if local is not None:
            bounds = matrix(local, 2, integer=True)
            if bounds.shape != (5, 2) or np.any(p < bounds[:, 0]) or np.any(p > bounds[:, 1]):
                raise ValueError("outside reviewed local range")
        return p
