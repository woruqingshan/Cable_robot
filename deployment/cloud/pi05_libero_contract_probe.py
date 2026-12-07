"""Offline-only probe of the pinned OpenPI π₀.₅-LIBERO input/output transforms.

This never loads weights, opens a server, or emits a robot command.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess

import numpy as np


OPENPI_REVISION = "c1e40ac360185778c98cf20da2820e22d2d415e7"
LIBERO_STATS_SHA256 = "b3a44bb2810436fb62917decaea58bd4d9110255df527dea21e8fd40c960bd84"
ASSET_ID = "physical-intelligence/libero"


def validate_observation(observation: dict) -> None:
    state = np.asarray(observation["observation/state"])
    if state.shape != (8,) or not np.issubdtype(state.dtype, np.number) or not np.isfinite(state).all():
        raise ValueError("LIBERO requires a finite eight-channel state")
    for key in ("observation/image", "observation/wrist_image"):
        image = np.asarray(observation[key])
        if image.ndim != 3 or image.shape[2] != 3 or image.dtype != np.uint8:
            raise ValueError(f"{key} requires uint8 HWC RGB")
    if not isinstance(observation["prompt"], str) or not observation["prompt"].strip():
        raise ValueError("LIBERO requires a nonempty language prompt")


def run(checkout: Path, assets_root: Path, data_home: Path) -> dict:
    checkout = checkout.resolve()
    actual_revision = subprocess.check_output(
        ["git", "-C", str(checkout), "rev-parse", "HEAD"], text=True
    ).strip()
    if actual_revision != OPENPI_REVISION:
        raise ValueError(f"OpenPI revision mismatch: {actual_revision}")
    if subprocess.check_output(
        ["git", "-C", str(checkout), "status", "--porcelain", "--untracked-files=no"], text=True
    ).strip():
        raise ValueError("OpenPI tracked sources are modified")
    stats_file = assets_root / ASSET_ID / "norm_stats.json"
    stats_sha256 = hashlib.sha256(stats_file.read_bytes()).hexdigest()
    if stats_sha256 != LIBERO_STATS_SHA256:
        raise ValueError(f"LIBERO normalization statistics mismatch: {stats_sha256}")
    os.environ["OPENPI_DATA_HOME"] = str(data_home.resolve())
    os.environ["JAX_PLATFORMS"] = "cpu"

    import openpi
    from openpi import transforms
    from openpi.training import config

    if not Path(openpi.__file__).resolve().is_relative_to(checkout / "src"):
        raise ValueError("Imported OpenPI is not from the pinned checkout")
    train_config = config.get_config("pi05_libero")
    model_config = train_config.model
    if (model_config.action_dim, model_config.action_horizon, model_config.discrete_state_input) != (32, 10, False):
        raise ValueError("Unexpected π₀.₅-LIBERO model contract")
    data_config = train_config.data.create(assets_root, model_config)
    if data_config.asset_id != ASSET_ID or not data_config.use_quantile_norm:
        raise ValueError("Unexpected π₀.₅-LIBERO normalization configuration")
    stats = data_config.norm_stats
    if stats is None or set(stats) != {"state", "actions"}:
        raise ValueError("Official LIBERO state/action statistics were not loaded")
    if len(stats["state"].q01) != 8 or len(stats["actions"].q01) != 7:
        raise ValueError("LIBERO normalization dimensions mismatch")

    low, high = stats["state"].q01, stats["state"].q99
    state = (low + high) / 2
    observation = {
        "observation/state": state.astype(np.float32),
        "observation/image": np.zeros((224, 224, 3), dtype=np.uint8),
        "observation/wrist_image": np.full((224, 224, 3), 127, dtype=np.uint8),
        "prompt": "pick up the object",
    }
    validate_observation(observation)
    frame = observation
    for transform in (
        *data_config.data_transforms.inputs,
        transforms.Normalize(stats, use_quantiles=True),
        *data_config.model_transforms.inputs,
    ):
        frame = transform(frame)
    normalized_state = np.asarray(frame["state"])
    if normalized_state.shape != (32,) or not np.allclose(normalized_state[:8], 0, atol=1e-4):
        raise ValueError("Official state quantile normalization or 32-D padding failed")
    if not np.allclose(normalized_state[8:], 0):
        raise ValueError("State padding is not zero")
    if (not bool(frame["image_mask"]["base_0_rgb"])
            or not bool(frame["image_mask"]["left_wrist_0_rgb"])
            or bool(frame["image_mask"]["right_wrist_0_rgb"])):
        raise ValueError("LIBERO camera masks mismatch")
    if len(frame["tokenized_prompt"]) == 0:
        raise ValueError("Official tokenizer returned no language tokens")

    normalized_actions = np.zeros((10, 32), dtype=np.float32)
    normalized_actions[:, :7] = np.linspace(-0.5, 0.5, 7, dtype=np.float32)
    # OpenPI Policy.infer passes the normalized, padded input state alongside
    # model actions; Unnormalize(strict=True) requires both statistics keys.
    output = {"state": normalized_state, "actions": normalized_actions}
    for transform in (
        *data_config.model_transforms.outputs,
        transforms.Unnormalize(stats, use_quantiles=True),
        *data_config.data_transforms.outputs,
    ):
        output = transform(output)
    actions = np.asarray(output["actions"])
    expected = (normalized_actions[0, :7] + 1) / 2 * (
        stats["actions"].q99 - stats["actions"].q01 + 1e-6
    ) + stats["actions"].q01
    if actions.shape != (10, 7) or not np.isfinite(actions).all():
        raise ValueError("Official LIBERO output shape or finiteness failed")
    if not np.allclose(actions[0], expected, atol=1e-6):
        raise ValueError("Official LIBERO action unnormalization failed")

    return {
        "status": "SOFTWARE_PASS",
        "scope": "offline_only; synthetic inputs and synthetic normalized actions; no checkpoint loaded",
        "openpi_revision": actual_revision,
        "train_config": train_config.name,
        "norm_stats_sha256": stats_sha256,
        "state_shape_before_after": [8, 32],
        "model_action_shape": [10, 32],
        "policy_action_shape": list(actions.shape),
        "camera_masks": {key: bool(value) for key, value in frame["image_mask"].items()},
        "state_quantile_midpoint_normalized_max_abs": float(np.abs(normalized_state[:8]).max()),
        "action_probe_first_row": actions[0].tolist(),
        "token_count": len(frame["tokenized_prompt"]),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--openpi-checkout", type=Path, required=True)
    parser.add_argument("--assets-root", type=Path, required=True)
    parser.add_argument("--data-home", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(run(args.openpi_checkout, args.assets_root, args.data_home), indent=2))


if __name__ == "__main__":
    main()
