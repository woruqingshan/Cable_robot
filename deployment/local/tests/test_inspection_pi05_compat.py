"""The existing Stage 1 inspection client accepts full π₀.₅ native chunks only as diagnostics."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest


MODULE = Path(__file__).resolve().parents[1] / "stage1_inspection.py"
spec = importlib.util.spec_from_file_location("stage1_inspection_pi05_test", MODULE)
inspection = importlib.util.module_from_spec(spec)
spec.loader.exec_module(inspection)


def candidate():
    return SimpleNamespace(policy=SimpleNamespace(policy_type="pi05_base"),
                           native_action_space="pi05_base_diagnostic_native_v1",
                           shape=[50, 32], values=[[0.0] * 32 for _ in range(50)],
                           horizon=SimpleNamespace(generated=50, transmitted=50),
                           synthetic=False, semantics="unknown")


def check(value):
    inspection.validate_candidate(value, policy_type="pi05_base",
                                  native_space="pi05_base_diagnostic_native_v1",
                                  shape=[50, 32])


def test_complete_native_chunk_passes():
    check(candidate())


@pytest.mark.parametrize("field,value,reason", [
    ("native_action_space", "smolvla_space", "UNEXPECTED_NATIVE_SPACE"),
    ("shape", [50, 6], "UNEXPECTED_NATIVE_SHAPE"),
    ("synthetic", True, "EXPECTED_NON_SYNTHETIC"),
    ("semantics", "absolute", "EXPECTED_NON_SYNTHETIC"),
])
def test_wrong_identity_shape_or_execution_claim_rejected(field, value, reason):
    action = candidate()
    setattr(action, field, value)
    with pytest.raises(ValueError, match=reason):
        check(action)


def test_truncated_native_values_rejected():
    action = candidate()
    action.values = action.values[:-1]
    with pytest.raises(ValueError, match="INCOMPLETE_NATIVE_ACTION"):
        check(action)
