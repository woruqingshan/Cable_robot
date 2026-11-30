"""Diagnostic π₀.₅ Base binding; native candidates never become robot actions."""
from io import BytesIO
from importlib.metadata import distribution
import json
import math
import os
from pathlib import Path
import subprocess
import tomllib
from time import perf_counter
from uuid import uuid4

from vla_protocol.action import NativeHorizon, PolicyActionChunk, PolicyIdentity
from vla_protocol.errors import VLAError
from vla_protocol.observation import identity_fields
from vla_protocol.research import ResearchObservation

from ..policy_base import Policy


class Pi05PolicyAdapter(Policy):
    model_type = "pi05"

    def __init__(self, config):
        self.settings = config
        self.model = self.policy = self.jax = None
        self.runtime_info = {}
        self.model_loaded = self.gpu_loaded = self.genuine_inference_verified = False
        self.identity = PolicyIdentity(
            policy_type="pi05_base", policy_version="official_openpi_rlt_diagnostic_v1",
            framework_revision=config.openpi_revision, checkpoint_revision=None,
            processor_id=config.native_spec.processor_id if config.native_spec else "unresolved",
            normalization_id=config.native_spec.normalization_id if config.native_spec else "unresolved",
        )
        self.native_action_spaces = [config.native_spec.space_id] if config.native_spec else []

    def start(self):
        c = self.settings
        c.require_pi05_pins()
        spec = c.native_spec
        if (spec.channels != [f"native_{index}" for index in range(32)]
                or spec.units != ["model_native"] * 32 or spec.semantics != "unknown"
                or spec.normalization_id != "diagnostic_zero_state_no_stats_v1"
                or spec.processor_id != "official_openpi_pi05_model_transforms_v1"
                or spec.space_id != "pi05_base_diagnostic_native_v1"
                or spec.step_s * 50 > 10):
            raise VLAError("MODEL_ACTION_MISMATCH", "π₀.₅ Base requires explicit 32-channel diagnostic native action declaration")
        checkout = Path(c.openpi_checkout).resolve()
        checkpoint = Path(c.checkpoint_path).resolve()
        data_home = Path(c.openpi_data_home).resolve()
        if not (checkpoint / "params" / "commit_success.txt").is_file():
            raise VLAError("CHECKPOINT_MISSING", "complete Orbax params checkpoint is unavailable")
        if not (data_home / "big_vision" / "paligemma_tokenizer.model").is_file():
            raise VLAError("TOKENIZER_MISSING", "cached official PaliGemma tokenizer is unavailable")
        try:
            actual = subprocess.check_output(["git", "-C", str(checkout), "rev-parse", "HEAD"], text=True).strip()
            dirty = subprocess.check_output(["git", "-C", str(checkout), "status", "--porcelain", "--untracked-files=no"], text=True).strip()
        except (OSError, subprocess.CalledProcessError) as exc:
            raise VLAError("OPENPI_CHECKOUT_MISSING", "pinned OpenPI checkout is unavailable") from exc
        if actual != c.openpi_revision or dirty:
            raise VLAError("OPENPI_REVISION_MISMATCH", "OpenPI checkout differs from the exact clean revision")
        lock = tomllib.loads((checkout / "uv.lock").read_text())
        lerobot_sources = [entry["source"].get("git", "") for entry in lock["package"] if entry["name"] == "lerobot"]
        if len(lerobot_sources) != 1 or "#" not in lerobot_sources[0]:
            raise VLAError("LEROBOT_REVISION_MISMATCH", "OpenPI lock has no exact LeRobot Git revision")
        expected_lerobot = lerobot_sources[0].rsplit("#", 1)[1]
        direct_url = json.loads(distribution("lerobot").read_text("direct_url.json") or "{}")
        actual_lerobot = direct_url.get("vcs_info", {}).get("commit_id")
        if actual_lerobot != expected_lerobot:
            raise VLAError("LEROBOT_REVISION_MISMATCH", "installed LeRobot differs from the OpenPI lock")
        os.environ["OPENPI_DATA_HOME"] = str(data_home)
        os.environ.setdefault("XLA_PYTHON_CLIENT_PREALLOCATE", "false")
        try:
            import jax
            import jax.numpy as jnp
            import openpi
            from openpi.models import model as model_module
            from openpi.models.pi0_config import Pi0Config
            from openpi.policies.policy import Policy as OfficialPolicy
            from openpi.training.config import ModelTransformFactory

            if not Path(openpi.__file__).resolve().is_relative_to(checkout / "src"):
                raise VLAError("OPENPI_REVISION_MISMATCH", "imported OpenPI does not come from the pinned checkout")
            if not any(device.platform == "gpu" for device in jax.devices()):
                raise VLAError("GPU_UNAVAILABLE", "JAX CUDA GPU is unavailable")
            began = perf_counter()
            model_config = Pi0Config(pi05=True)
            params = model_module.restore_params(checkpoint / "params", dtype=jnp.bfloat16)
            self.model = model_config.load(params, remove_extra_params=False)
            self.policy = OfficialPolicy(self.model, transforms=ModelTransformFactory()(model_config).inputs,
                                         output_transforms=[])
            self.jax = jax
            self.runtime_info = {
                "model_load_s": perf_counter() - began,
                "jax_version": jax.__version__,
                "jax_devices": [str(device) for device in jax.devices()],
                "openpi_source": str(Path(openpi.__file__).resolve()),
                "lerobot_revision": actual_lerobot,
                "input_status": "diagnostic D405 RGB and language; six zero state values without source statistics",
                "native_action_shape": [50, 32],
                "execution_enabled": False,
            }
            self.model_loaded = self.gpu_loaded = True
        except VLAError:
            raise
        except Exception as exc:
            raise VLAError("MODEL_LOAD_FAILED", "official Orbax π₀.₅ Base loading failed: " + str(exc)) from exc

    def reset(self, context=None, reason="session_change"):
        self.runtime_info = {**self.runtime_info, "reset_count": self.runtime_info.get("reset_count", 0) + 1,
                             "last_reset_reason": reason}

    def predict(self, observation):
        if not self.model_loaded:
            raise VLAError("POLICY_NOT_READY", "π₀.₅ Base has not loaded")
        if not isinstance(observation, ResearchObservation):
            raise VLAError("DIAGNOSTIC_ONLY", "π₀.₅ Base has no validated JetRover state or action mapping")
        if len(observation.images) != 1 or observation.images[0].camera_id != "real_rgb":
            raise VLAError("CAMERA_MAPPING_UNKNOWN", "diagnostic π₀.₅ input requires one D405 real_rgb image")
        from PIL import Image
        import numpy as np

        payload = observation.images[0]
        with Image.open(BytesIO(payload.payload())) as image:
            if image.mode != "RGB" or image.size != (payload.width, payload.height):
                raise VLAError("INVALID_IMAGE", "decoded D405 RGB differs from its descriptor")
            rgb = np.asarray(image).copy()
        blank = np.zeros_like(rgb)
        frame = {
            "image": {"base_0_rgb": rgb, "left_wrist_0_rgb": blank, "right_wrist_0_rgb": blank},
            "image_mask": {"base_0_rgb": np.array(True), "left_wrist_0_rgb": np.array(False),
                           "right_wrist_0_rgb": np.array(False)},
            "state": np.zeros((6,), dtype=np.float32),
            "prompt": observation.instruction,
        }
        began = perf_counter()
        try:
            result = self.policy.infer(frame)
        except Exception as exc:
            raise VLAError("MODEL_INFERENCE_FAILED", "official π₀.₅ inference failed: " + str(exc)) from exc
        actions = np.asarray(result["actions"])
        if actions.shape != (50, 32):
            raise VLAError("MODEL_ACTION_MISMATCH", "π₀.₅ Base did not return its complete 50×32 native action")
        if not np.isfinite(actions).all():
            raise VLAError("MODEL_ACTION_NONFINITE", "π₀.₅ Base returned NaN or Inf")
        values = actions.tolist()
        if any(not math.isfinite(value) for row in values for value in row):
            raise VLAError("MODEL_ACTION_NONFINITE", "native action serialization is nonfinite")
        elapsed = perf_counter() - began
        spec = self.settings.native_spec
        self.runtime_info = {**self.runtime_info, "last_inference_s": elapsed,
                             "last_official_model_ms": result["policy_timing"]["infer_ms"]}
        self.genuine_inference_verified = True
        return PolicyActionChunk(
            **identity_fields(observation), action_id=str(uuid4()), policy=self.identity,
            native_action_space=spec.space_id, channel_names=spec.channels, units=spec.units,
            semantics=spec.semantics, shape=[50, 32], values=values,
            time_offsets_s=[spec.step_s * (index + 1) for index in range(50)],
            horizon=NativeHorizon(generated=50, transmitted=50),
            inference_duration_s=elapsed, synthetic=False,
        )

    def close(self):
        self.policy = self.model = self.jax = None
        self.model_loaded = self.gpu_loaded = self.genuine_inference_verified = False
