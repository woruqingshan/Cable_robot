"""Software-only LIBERO camera binding and native response tests."""

from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from fastapi.testclient import TestClient

from vla_protocol.errors import VLAError
from vla_protocol import codec
from deployment.local.test_support import observation as canonical_observation
from vla_protocol.research import ResearchObservation
from vla_server.config import load_config
from vla_server.libero_camera import LiberoCameraAdapter, LiberoCameraConfig
from vla_server.policy_factory import create_policy
from vla_server.app import create_app



ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "deployment/cloud/config/pi05_libero.research.example.yaml"
SAMPLE = ROOT / "docs/real_operation/experiments/stage1_e2e_20261124/observation_samples/real_observation.json"


def sample():
    return json.loads(SAMPLE.read_text())


def research(dual=False, skew_ns=10_000_000, *, age=.1, verified=True):
    data = sample()
    data["images"][0]["camera_id"] = "wrist_rgb"
    if dual:
        env = deepcopy(data["images"][0])
        env["camera_id"] = "environment_rgb"
        env["stamp"]["nanoseconds"] += skew_ns
        data["images"].append(env)
    data["timing_evidence"].update(environment_image_receive_age_s=age,
                                   camera_time_semantics_verified=verified)
    return ResearchObservation.model_validate(data)


def adapter(policy="duplicate_if_unusable"):
    return LiberoCameraAdapter(LiberoCameraConfig(missing_environment_policy=policy))


def test_single_duplicate_and_provenance():
    original = research()
    before = original.model_dump()
    bound = adapter().bind(original)
    assert bound.provenance["camera_mode"] == "duplicated_single_wrist"
    assert bound.provenance["fallback_reason"] == "environment_missing"
    assert not bound.provenance["distinct_source_cameras"]
    assert np.array_equal(bound.images["observation/image"], bound.images["observation/wrist_image"])
    assert bound.images["observation/image"] is not bound.images["observation/wrist_image"]
    assert original.model_dump() == before


def test_dual_binding_skew_and_fallback():
    a = adapter()
    dual = research(dual=True)
    bound = a.bind(dual)
    assert bound.provenance["camera_mode"] == "distinct_dual_camera"
    assert bound.provenance["model_slots"]["observation/image"]["camera_id"] == "environment_rgb"
    assert bound.provenance["model_slots"]["observation/wrist_image"]["camera_id"] == "wrist_rgb"
    assert a.bind(dual).provenance["fallback_reason"] == "environment_repeated_or_time_reversed"
    reversed_data = dual.model_dump()
    reversed_data["images"][1]["stamp"]["nanoseconds"] -= 1_000_000
    assert a.bind(ResearchObservation.model_validate(reversed_data)).provenance["fallback_reason"] == "environment_repeated_or_time_reversed"
    b = adapter()
    assert b.bind(research(dual=True, skew_ns=100_000_000)).provenance["fallback_reason"] == "camera_skew_exceeded"
    assert b.bind(research(dual=True, age=.6)).provenance["fallback_reason"] == "environment_stale_or_receive_age_missing"
    assert b.bind(research(dual=True, verified=False)).provenance["fallback_reason"] == "camera_time_semantics_unverified"
    other_clock = research(dual=True).model_dump()
    other_clock["images"][1]["stamp"]["clock_domain"] = "other_camera_clock"
    assert b.bind(ResearchObservation.model_validate(other_clock)).provenance["fallback_reason"] == "camera_clock_domain_mismatch"
    with pytest.raises(VLAError):
        adapter("duplicate_if_missing").bind(research(dual=True, skew_ns=100_000_000))
    with pytest.raises(VLAError):
        adapter("reject").bind(research())


def test_missing_wrist_and_legacy_alias_gate():
    legacy = sample()
    old = ResearchObservation.model_validate(legacy)
    with pytest.raises(VLAError):
        adapter().bind(old)
    enabled = LiberoCameraAdapter(LiberoCameraConfig(missing_environment_policy="duplicate_if_missing",
                                                     legacy_real_rgb_as_wrist=True))
    assert enabled.bind(old).provenance["source_camera_id"] == "real_rgb"


def test_backend_mock_official_policy_and_native_provenance():
    config = load_config(CONFIG)
    policy = create_policy(config.policy)
    policy.model_loaded = True
    policy.runtime_info = {"checkpoint": {"norm_stats_sha256": "b3a"}}
    calls = []

    def transform(frame):
        calls.append(frame)
        return {"image_mask": {"base_0_rgb": np.array(True), "left_wrist_0_rgb": np.array(True),
                               "right_wrist_0_rgb": np.array(False)}}

    def infer(frame):
        return {"actions": np.arange(70, dtype=np.float32).reshape(10, 7) / 100,
                "policy_timing": {"infer_ms": 12.0}}

    policy.policy = SimpleNamespace(_input_transform=transform, infer=infer)
    result = policy.predict(research())
    assert result.shape == [10, 7] and result.values[-1][-1] == pytest.approx(.69)
    assert result.research_metadata["state_source"].startswith("synthetic_diagnostic_zero")
    assert result.research_metadata["time_offsets_source"].startswith("research_only")
    assert result.research_metadata["image_masks"]["right_wrist_0_rgb"] is False
    assert calls[0]["observation/state"].shape == (8,)
    with pytest.raises(VLAError) as error:
        policy.predict(SimpleNamespace())
    assert error.value.code == "DIAGNOSTIC_ONLY"


def test_http_software_path_and_infer_boundary():
    config = load_config(CONFIG)
    policy = create_policy(config.policy)
    policy.start = lambda: None
    policy.model_loaded = True
    policy.runtime_info = {"checkpoint": {"norm_stats_sha256": "fixture"}}
    policy.policy = SimpleNamespace(
        _input_transform=lambda frame: {"image_mask": {"base_0_rgb": np.array(True),
            "left_wrist_0_rgb": np.array(True), "right_wrist_0_rgb": np.array(False)}},
        infer=lambda frame: {"actions": np.zeros((10, 7), dtype=np.float32),
                             "policy_timing": {"infer_ms": 1.0}})
    with TestClient(create_app(policy=policy, config=config)) as client:
        assert client.get("/health").json()["supported_robot_profiles"] == []
        response = client.post("/v1/inspect", content=codec.dumps(ResearchObservation.model_validate(sample())),
                               headers={"Content-Type": "application/json"})
        assert response.status_code == 200, response.text
        assert response.json()["shape"] == [10, 7]
        denied = client.post("/v1/infer", content=codec.dumps(canonical_observation()),
                             headers={"Content-Type": "application/json"})
        assert denied.status_code == 422 and denied.json()["code"] == "DIAGNOSTIC_ONLY"
