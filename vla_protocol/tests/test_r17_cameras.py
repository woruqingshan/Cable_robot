"""Offline dual-camera research protocol regression."""

from copy import deepcopy
import json
from pathlib import Path
import pytest

from vla_protocol import codec
from vla_protocol.errors import VLAError
from vla_protocol.research import ResearchObservation

SAMPLE = Path(__file__).resolve().parents[2] / "docs/real_operation/experiments/stage1_e2e_20261124/observation_samples/real_observation.json"


def sample():
    return json.loads(SAMPLE.read_text())


def _camera(camera_id, shift_ns=0):
    image = deepcopy(sample()["images"][0])
    image["camera_id"] = camera_id
    image["stamp"]["nanoseconds"] += shift_ns
    return image


@pytest.mark.parametrize("ids", [["real_rgb"], ["wrist_rgb"], ["wrist_rgb", "environment_rgb"]])
def test_legacy_single_and_dual_roundtrip(ids):
    data = sample()
    data["images"] = [_camera(name, index * 10_000_000) for index, name in enumerate(ids)]
    item = ResearchObservation.model_validate(data)
    assert codec.loads(codec.dumps(item), ResearchObservation) == item


@pytest.mark.parametrize("ids", [["environment_rgb"], ["wrist_rgb", "wrist_rgb"],
                                  ["real_rgb", "environment_rgb"], ["unknown_rgb"]])
def test_bad_roles_rejected(ids):
    data = sample()
    data["images"] = [_camera(name) for name in ids]
    with pytest.raises(Exception):
        ResearchObservation.model_validate(data)


def test_image_hash_descriptor_and_body_ceiling():
    data = sample()
    data["images"] = [_camera("wrist_rgb"), _camera("environment_rgb")]
    item = ResearchObservation.model_validate(data)
    wire = codec.dumps(item)
    assert len(wire) < 6_000_000
    with pytest.raises(VLAError) as error:
        codec.loads(wire + b" " * 6_000_000, ResearchObservation)
    assert error.value.code == "PAYLOAD_TOO_LARGE"
    for field, invalid in (("sha256", "0" * 64), ("codec", "jpeg"), ("pixel_encoding", "bgr8"), ("width", 2048)):
        changed = deepcopy(data)
        changed["images"][1][field] = invalid
        with pytest.raises(Exception):
            ResearchObservation.model_validate(changed)
