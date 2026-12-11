"""Research-only LIBERO camera roles; no model weights or robot control."""

from dataclasses import dataclass
from io import BytesIO
from typing import Literal

import numpy as np
from PIL import Image
from pydantic import Field
from vla_protocol.errors import VLAError
from vla_protocol.camera_pairing import validate_host_pair_evidence
from vla_protocol.profiles import StrictModel


class LiberoCameraConfig(StrictModel):
    wrist_required: Literal[True] = True
    environment_optional: Literal[True] = True
    missing_environment_policy: Literal["reject", "duplicate_if_missing", "duplicate_if_unusable"] = "reject"
    max_camera_skew_s: float = Field(default=0.05, ge=0, le=0.5)
    max_observation_age_s: float = Field(default=0.5, gt=0, le=0.5)
    legacy_real_rgb_as_wrist: bool = False
    allow_host_receive_diagnostic: bool = False


@dataclass(frozen=True)
class CameraBinding:
    images: dict[str, np.ndarray]
    provenance: dict


def _decode(payload):
    with Image.open(BytesIO(payload.payload())) as image:
        if image.mode != "RGB" or image.size != (payload.width, payload.height):
            raise VLAError("INVALID_IMAGE", "LIBERO RGB differs from declared image")
        return np.asarray(image).copy()


class LiberoCameraAdapter:
    def __init__(self, config: LiberoCameraConfig):
        self.config = config
        self.last_environment_stamp = {}

    def reset(self):
        self.last_environment_stamp.clear()

    def bind(self, observation) -> CameraBinding:
        images = {image.camera_id: image for image in observation.images}
        wrist = images.get("wrist_rgb")
        if wrist is None and self.config.legacy_real_rgb_as_wrist:
            wrist = images.get("real_rgb")
        if wrist is None:
            raise VLAError("CAMERA_MAPPING_MISSING", "wrist_rgb required; real_rgb needs explicit legacy alias")
        wrist_age = observation.timing_evidence.get("image_receive_age_s")
        if type(wrist_age) not in (int, float) or not 0 <= wrist_age <= self.config.max_observation_age_s:
            raise VLAError("STALE_OBSERVATION", "wrist image receive age invalid")

        environment = images.get("environment_rgb")
        reason = None
        skew_s = None
        if environment is None:
            reason = "environment_missing"
        else:
            key = (observation.robot_id, observation.session_id)
            stamp = environment.stamp.nanoseconds
            previous = self.last_environment_stamp.get(key)
            skew_s = abs(stamp - wrist.stamp.nanoseconds) / 1e9 if environment.stamp.clock_domain == wrist.stamp.clock_domain else None
            evidence = observation.timing_evidence
            age = evidence.get("environment_image_receive_age_s")
            diagnostic = evidence.get("pairing_basis") == "host_receive_diagnostic"
            if diagnostic:
                if not self.config.allow_host_receive_diagnostic:
                    reason = "host_receive_diagnostic_not_enabled"
                else:
                    try:
                        skew_s = validate_host_pair_evidence(evidence, wrist, environment,
                            max_skew_s=self.config.max_camera_skew_s,
                            max_age_s=self.config.max_observation_age_s)
                    except ValueError as exc:
                        reason = str(exc)
            elif environment.stamp.clock_domain != wrist.stamp.clock_domain:
                reason = "camera_clock_domain_mismatch"
            elif evidence.get("camera_time_semantics_verified") is not True:
                reason = "camera_time_semantics_unverified"
            if reason is None and (type(age) not in (int, float) or not 0 <= age <= self.config.max_observation_age_s):
                reason = "environment_stale_or_receive_age_missing"
            elif reason is None and previous is not None and stamp <= previous:
                reason = "environment_repeated_or_time_reversed"
            elif reason is None and skew_s > self.config.max_camera_skew_s:
                reason = "camera_skew_exceeded"
            if reason is None:
                self.last_environment_stamp[key] = stamp

        if reason:
            if (self.config.missing_environment_policy == "reject"
                    or self.config.missing_environment_policy == "duplicate_if_missing" and environment is not None):
                raise VLAError("CAMERA_MAPPING_MISSING" if environment is None else "CAMERA_SYNC_INVALID", reason)
            base = wrist
            mode = "duplicated_single_wrist"
        else:
            base = environment
            mode = "distinct_dual_camera"
        wrist_rgb = _decode(wrist)
        base_rgb = wrist_rgb.copy() if base is wrist else _decode(base)
        provenance = {
            "camera_mode": mode,
            "pairing_basis": observation.timing_evidence.get("pairing_basis", "source_verified"),
            "physical_synchronization_verified": False,
            "camera_provenance": observation.timing_evidence.get("camera_provenance", {}),
            "fallback_reason": reason,
            "source_camera_id": wrist.camera_id,
            "source_image_sha256": wrist.sha256,
            "model_slots": {
                "observation/image": {"camera_id": base.camera_id, "sha256": base.sha256},
                "observation/wrist_image": {"camera_id": wrist.camera_id, "sha256": wrist.sha256},
            },
            "source_capture_stamps_ns": {"wrist": wrist.stamp.nanoseconds,
                                          "environment": environment.stamp.nanoseconds if environment else None},
            "receive_ages_s": {"wrist": wrist_age,
                               "environment": observation.timing_evidence.get("environment_image_receive_age_s")},
            "camera_to_camera_skew_s": skew_s,
            "camera_time_semantics_verified": observation.timing_evidence.get("camera_time_semantics_verified") is True,
            "distinct_source_cameras": base is not wrist,
            "real_dual_camera_hardware_verified": False,
            "max_camera_skew_s": self.config.max_camera_skew_s,
        }
        return CameraBinding({"observation/image": base_rgb, "observation/wrist_image": wrist_rgb}, provenance)
