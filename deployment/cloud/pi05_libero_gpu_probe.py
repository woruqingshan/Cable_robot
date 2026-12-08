"""Offline-only π₀.₅-LIBERO checkpoint and controlled GPU inference probe.

Never starts a service or emits robot commands. All images are synthetic.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

import numpy as np


OPENPI_REVISION = "c1e40ac360185778c98cf20da2820e22d2d415e7"
STATS_SHA256 = "b3a44bb2810436fb62917decaea58bd4d9110255df527dea21e8fd40c960bd84"
EXPECTED_FILES = 16
EXPECTED_BYTES = 12_439_085_481
ASSET_ID = "physical-intelligence/libero"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def checkpoint_audit(checkpoint: Path) -> dict:
    if not checkpoint.is_dir() or not (checkpoint / "params" / "_METADATA").is_file():
        raise ValueError("LIBERO Orbax checkpoint root or params metadata missing")
    files = [path for path in checkpoint.rglob("*") if path.is_file()]
    byte_count = sum(path.stat().st_size for path in files)
    if len(files) != EXPECTED_FILES or byte_count != EXPECTED_BYTES:
        raise ValueError(f"LIBERO object listing mismatch: {len(files)} files, {byte_count} bytes")
    stats_file = checkpoint / "assets" / ASSET_ID / "norm_stats.json"
    if sha256(stats_file) != STATS_SHA256:
        raise ValueError("LIBERO normalization statistics SHA256 mismatch")
    return {
        "path": str(checkpoint), "file_count": len(files), "bytes": byte_count,
        "norm_stats_sha256": STATS_SHA256,
        "params_metadata_sha256": sha256(checkpoint / "params" / "_METADATA"),
        "params_sharding_sha256": sha256(checkpoint / "params" / "_sharding"),
    }


def gpu_memory_mib() -> int | None:
    result = subprocess.run(
        ["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
        text=True, capture_output=True, check=False,
    )
    return int(result.stdout.strip().splitlines()[0]) if result.returncode == 0 else None


def summarize(actions: np.ndarray) -> dict:
    return {
        "shape": list(actions.shape),
        "finite": bool(np.isfinite(actions).all()),
        "min": np.min(actions, axis=0).tolist(),
        "max": np.max(actions, axis=0).tolist(),
        "mean": np.mean(actions, axis=0).tolist(),
        "values": actions.tolist(),
    }


def run(checkpoint: Path, checkout: Path, data_home: Path) -> dict:
    checkpoint, checkout = checkpoint.resolve(), checkout.resolve()
    audit = checkpoint_audit(checkpoint)
    revision = subprocess.check_output(["git", "-C", str(checkout), "rev-parse", "HEAD"], text=True).strip()
    dirty = subprocess.check_output(
        ["git", "-C", str(checkout), "status", "--porcelain", "--untracked-files=no"], text=True
    ).strip()
    if revision != OPENPI_REVISION or dirty:
        raise ValueError("Pinned OpenPI revision or clean tracked source mismatch")
    os.environ["OPENPI_DATA_HOME"] = str(data_home.resolve())
    os.environ["XLA_PYTHON_CLIENT_PREALLOCATE"] = "false"

    import importlib.metadata as metadata
    import jax
    import openpi
    from openpi import transforms
    from openpi.policies import libero_policy, policy_config
    from openpi.training import config

    if not Path(openpi.__file__).resolve().is_relative_to(checkout / "src"):
        raise ValueError("Imported OpenPI differs from pinned checkout")
    devices = jax.devices()
    if len(devices) != 1 or devices[0].platform != "gpu":
        raise RuntimeError(f"JAX GPU unavailable: {devices}")
    train_config = config.get_config("pi05_libero")
    if (train_config.model.action_horizon, train_config.model.action_dim,
            train_config.model.discrete_state_input) != (10, 32, False):
        raise ValueError("Unexpected official π₀.₅-LIBERO model config")

    memory_before = gpu_memory_mib()
    started = time.perf_counter()
    policy = policy_config.create_trained_policy(train_config, checkpoint)
    load_s = time.perf_counter() - started
    memory_after_load = gpu_memory_mib()
    input_transforms = list(policy._input_transform.transforms)
    output_transforms = list(policy._output_transform.transforms)
    normalizers = [item for item in input_transforms if isinstance(item, transforms.Normalize)]
    unnormalizers = [item for item in output_transforms if isinstance(item, transforms.Unnormalize)]
    if (len(normalizers) != 1 or len(unnormalizers) != 1
            or not normalizers[0].use_quantiles or not unnormalizers[0].use_quantiles
            or set(normalizers[0].norm_stats) != {"state", "actions"}
            or set(unnormalizers[0].norm_stats) != {"state", "actions"}):
        raise ValueError("Official LIBERO quantile Normalize/Unnormalize pipeline missing")

    # Begin with the official synthetic example and make its random values
    # reproducible. A single explicit noise tensor is reused in every call.
    np.random.seed(7)
    base = libero_policy.make_libero_example()
    rng = np.random.default_rng(7)
    noise = rng.standard_normal((10, 32)).astype(np.float32)
    state_a = np.asarray(base["observation/state"], dtype=np.float32).copy()
    state_b = state_a.copy()
    state_b[0] += 0.05
    variations = {
        "baseline": base,
        "repeat": dict(base),
        "state_changed": {**base, "observation/state": state_b},
        "language_changed": {**base, "prompt": "put the object into the drawer"},
        "external_image_changed": {**base, "observation/image": 255 - base["observation/image"]},
        "wrist_image_changed": {**base, "observation/wrist_image": 255 - base["observation/wrist_image"]},
    }
    processed_a = policy._input_transform(dict(base))
    processed_b = policy._input_transform(dict(variations["state_changed"]))
    processed_state_delta = float(np.max(np.abs(
        np.asarray(processed_a["state"]) - np.asarray(processed_b["state"])
    )))
    if processed_state_delta <= 0:
        raise ValueError("State perturbation vanished before model input")
    prompt_tokens_equal = bool(np.array_equal(
        processed_a["tokenized_prompt"], processed_b["tokenized_prompt"]
    ))
    camera_masks = {name: bool(value) for name, value in processed_a["image_mask"].items()}
    records = {}
    baseline = None
    for name, observation in variations.items():
        before = time.perf_counter()
        result = policy.infer(observation, noise=noise)
        latency_s = time.perf_counter() - before
        actions = np.asarray(result["actions"], dtype=np.float32)
        if actions.shape != (10, 7) or not np.isfinite(actions).all():
            raise RuntimeError(f"{name}: invalid actual model output")
        if baseline is None:
            baseline = actions.copy()
        delta = actions - baseline
        records[name] = {
            "latency_s": latency_s,
            "official_model_ms": float(result["policy_timing"]["infer_ms"]),
            "delta_max_abs": float(np.max(np.abs(delta))),
            "delta_mean_abs": float(np.mean(np.abs(delta))),
            "delta_l2": float(np.linalg.norm(delta)),
            "actions": summarize(actions),
            "gpu_memory_used_mib": gpu_memory_mib(),
        }

    return {
        "scope": "offline_only/research_inspection; synthetic images, state, language; no robot execution",
        "checkpoint": audit,
        "source_revision": revision,
        "config": train_config.name,
        "jax_version": jax.__version__,
        "jaxlib_version": metadata.version("jaxlib"),
        "jax_cuda12_plugin_version": metadata.version("jax-cuda12-plugin"),
        "gpu": str(devices[0]),
        "load_s": load_s,
        "gpu_memory_mib": {"before": memory_before, "after_load": memory_after_load},
        "gpu_memory_stats": devices[0].memory_stats(),
        "official_transforms": {
            "input": [type(item).__name__ for item in input_transforms],
            "output": [type(item).__name__ for item in output_transforms],
            "quantile_normalization": True,
            "processed_state_delta_max_abs": processed_state_delta,
            "state_prompt_tokens_equal": prompt_tokens_equal,
            "camera_masks": camera_masks,
        },
        "controlled_noise": {"seed": 7, "shape": list(noise.shape), "sha256": hashlib.sha256(noise.tobytes()).hexdigest()},
        "state_probe": {"state_a": state_a.tolist(), "state_b": state_b.tolist()},
        "runs": records,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--openpi-checkout", type=Path, required=True)
    parser.add_argument("--data-home", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = run(args.checkpoint, args.openpi_checkout, args.data_home)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({
        "scope": result["scope"], "gpu": result["gpu"], "load_s": result["load_s"],
        "checkpoint": result["checkpoint"],
        "runs": {key: {k: val[k] for k in ("latency_s", "delta_max_abs", "delta_mean_abs")}
                 for key, val in result["runs"].items()},
        "output": str(args.output),
    }, indent=2))


if __name__ == "__main__":
    main()
