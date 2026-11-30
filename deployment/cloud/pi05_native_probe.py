"""Diagnostic-only π₀.₅ Base GPU probe using official OpenPI Orbax and transforms.

The zero state is a model-input smoke test, not a JetRover state mapping.
The output remains the model's native, unnormalized 50×32 action tensor.
"""
import argparse
import base64
from io import BytesIO
import json
import os
from pathlib import Path
import time

os.environ.setdefault("XLA_PYTHON_CLIENT_PREALLOCATE", "false")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", required=True)
    parser.add_argument("--image")
    parser.add_argument("--observation", help="Recorded ResearchObservation JSON; image/prompt only, never its uncalibrated robot state")
    parser.add_argument("--repeats", type=int, default=3)
    args = parser.parse_args()
    import jax
    import jax.numpy as jnp
    import numpy as np
    from PIL import Image
    from openpi.models import model as model_module
    from openpi.models.pi0_config import Pi0Config
    from openpi.policies.policy import Policy
    from openpi.training.config import ModelTransformFactory

    devices = [str(device) for device in jax.devices()]
    if not any(device.platform == "gpu" for device in jax.devices()):
        raise RuntimeError(f"JAX CUDA GPU unavailable: {devices}")
    checkpoint = Path(args.checkpoint).resolve()
    config = Pi0Config(pi05=True)
    started = time.perf_counter()
    params = model_module.restore_params(checkpoint / "params", dtype=jnp.bfloat16)
    restored = time.perf_counter()
    model = config.load(params, remove_extra_params=False)
    loaded = time.perf_counter()
    policy = Policy(model, transforms=ModelTransformFactory()(config).inputs, output_transforms=[])

    prompt = "Pick up the object."
    if args.observation:
        record = json.loads(Path(args.observation).read_text())
        if record.get("source_profile", {}).get("profile_id") != "real_research_inspection_v1":
            raise ValueError("Only recorded research inspection input is supported")
        payload = base64.b64decode(record["images"][0]["data_base64"], validate=True)
        with Image.open(BytesIO(payload)) as image:
            rgb = np.asarray(image.convert("RGB")).copy()
        prompt = record["instruction"]
    elif args.image:
        with Image.open(args.image) as image:
            rgb = np.asarray(image.convert("RGB")).copy()
    else:
        rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    image_keys = model_module.IMAGE_KEYS
    observation = {
        "image": {image_keys[0]: rgb, image_keys[1]: np.zeros_like(rgb), image_keys[2]: np.zeros_like(rgb)},
        "image_mask": {image_keys[0]: np.array(True), image_keys[1]: np.array(False), image_keys[2]: np.array(False)},
        "state": np.zeros((6,), dtype=np.float32),
        "prompt": prompt,
    }
    timings = []
    for _ in range(args.repeats):
        begin = time.perf_counter()
        result = policy.infer(observation)
        timings.append(time.perf_counter() - begin)
        actions = result["actions"]
        if actions.shape != (50, 32) or not np.isfinite(actions).all():
            raise RuntimeError(f"Invalid native action output: shape={actions.shape}, finite={np.isfinite(actions).all()}")
    device = jax.devices()[0]
    stats = device.memory_stats() or {}
    report = {
        "diagnostic_only": True,
        "checkpoint": str(checkpoint),
        "device": devices,
        "jax_version": jax.__version__,
        "restore_s": restored - started,
        "model_load_s": loaded - restored,
        "inference_s": timings,
        "native_shape": list(actions.shape),
        "native_dtype": str(actions.dtype),
        "finite": bool(np.isfinite(actions).all()),
        "min": float(actions.min()),
        "max": float(actions.max()),
        "image_shape": list(rgb.shape),
        "image_source": args.observation or args.image or "black_synthetic",
        "valid_camera": image_keys[0],
        "masked_cameras": list(image_keys[1:]),
        "state": "six diagnostic zeros; no normalization or robot mapping",
        "gpu_memory_stats": {key: value for key, value in stats.items() if key in {"bytes_in_use", "peak_bytes_in_use", "bytes_limit"}},
    }
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
