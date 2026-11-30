"""The π₀.₅ service exposes diagnostic native actions without an execution mapping."""
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from vla_protocol import codec
from vla_protocol.errors import VLAError
from vla_protocol.profiles import RuntimeLimits
from vla_protocol.research import ResearchObservation
from vla_server.config import load_config
from vla_server.policy_factory import create_policy


ROOT = Path(__file__).resolve().parents[2]
EXAMPLE = ROOT / "deployment/cloud/config/pi05.diagnostic.example.yaml"
SAMPLE = ROOT / "docs/real_operation/experiments/stage1_e2e_20261124/observation_samples/real_observation.json"


def test_pi05_configuration_is_lazy_and_requires_pins():
    config = load_config(EXAMPLE)
    policy = create_policy(config.policy)
    assert policy.model_type == "pi05"
    assert config.research_inspection_enabled
    assert len(config.policy.native_spec.channels) == 32
    assert config.policy.native_spec.semantics == "unknown"
    config.policy.require_pi05_pins()
    with pytest.raises(VLAError) as error:
        create_policy(config.policy.model_copy(update={"checkpoint_path": None})).start()
    assert error.value.code == "DEPLOYMENT_UNRESOLVED"


def test_pi05_research_frame_preserves_native_chunk_and_rejects_canonical_input():
    config = load_config(EXAMPLE)
    policy = create_policy(config.policy)
    observation = codec.loads(SAMPLE.read_bytes(), ResearchObservation, RuntimeLimits(max_horizon=64))
    calls = []

    def official_infer(frame):
        calls.append(frame)
        return {"actions": np.arange(50 * 32, dtype=np.float32).reshape(50, 32) / 1000,
                "policy_timing": {"infer_ms": 12.5}}

    policy.policy = SimpleNamespace(infer=official_infer)
    policy.model_loaded = True
    result = policy.predict(observation)
    assert result.shape == [50, 32] and result.horizon.generated == result.horizon.transmitted == 50
    assert result.values[-1][-1] == pytest.approx(1.599)
    assert result.semantics == "unknown" and result.native_action_space == "pi05_base_diagnostic_native_v1"
    assert calls[0]["image"]["base_0_rgb"].shape == (480, 848, 3)
    assert calls[0]["image_mask"]["left_wrist_0_rgb"].item() is False
    assert np.array_equal(calls[0]["state"], np.zeros(6, dtype=np.float32))
    with pytest.raises(VLAError) as error:
        policy.predict(SimpleNamespace())
    assert error.value.code == "DIAGNOSTIC_ONLY"
