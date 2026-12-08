"""Official π₀.₅-LIBERO policy for research inspection only."""

import os
from hashlib import sha256
from importlib.metadata import distribution
from pathlib import Path
import subprocess
import json
import tomllib
from time import perf_counter
from uuid import uuid4

from vla_protocol.action import NativeHorizon, PolicyActionChunk, PolicyIdentity
from vla_protocol.errors import VLAError
from vla_protocol.observation import identity_fields
from vla_protocol.research import ResearchObservation

from ..libero_camera import LiberoCameraAdapter
from ..policy_base import Policy


class Pi05LiberoPolicyAdapter(Policy):
    model_type = "pi05_libero"

    def __init__(self, config):
        self.settings = config
        self.camera = LiberoCameraAdapter(config.camera_adapter) if config.camera_adapter else None
        self.policy = None
        self.runtime_info = {}
        self.model_loaded = self.gpu_loaded = self.genuine_inference_verified = False
        spec = config.native_spec
        self.identity = PolicyIdentity(policy_type="pi05_libero", policy_version="official_openpi_libero_research_v1",
            framework_revision=config.openpi_revision, checkpoint_revision=None,
            processor_id=spec.processor_id if spec else "unresolved",
            normalization_id=spec.normalization_id if spec else "unresolved")
        self.native_action_spaces = [spec.space_id] if spec else []

    def start(self):
        c = self.settings
        c.require_pi05_libero_pins()
        spec = c.native_spec
        if (spec.space_id != "pi05_libero_osc_pose_native_v1" or spec.channels !=
                ["delta_x", "delta_y", "delta_z", "delta_axis_angle_x", "delta_axis_angle_y", "delta_axis_angle_z", "gripper_command"]
                or spec.units != ["controller_input"] * 7 or spec.semantics != "unknown"
                or spec.processor_id != "official_openpi_pi05_libero_v1"
                or spec.normalization_id != "libero_quantile_checkpoint_stats_v1"):
            raise VLAError("MODEL_ACTION_MISMATCH", "LIBERO requires the declared seven-channel controller action contract")
        checkout = Path(c.openpi_checkout).resolve()
        checkpoint = Path(c.checkpoint_path).resolve()
        data_home = Path(c.openpi_data_home).resolve()
        try:
            revision = subprocess.check_output(["git", "-C", str(checkout), "rev-parse", "HEAD"], text=True).strip()
            dirty = subprocess.check_output(["git", "-C", str(checkout), "status", "--porcelain", "--untracked-files=no"], text=True).strip()
        except (OSError, subprocess.CalledProcessError) as exc:
            raise VLAError("OPENPI_CHECKOUT_MISSING", "pinned OpenPI checkout unavailable") from exc
        if revision != "c1e40ac360185778c98cf20da2820e22d2d415e7" or revision != c.openpi_revision or dirty:
            raise VLAError("OPENPI_REVISION_MISMATCH", "OpenPI revision differs from R1.6 validated checkout")
        lock = tomllib.loads((checkout / "uv.lock").read_text())
        sources = [entry["source"].get("git", "") for entry in lock["package"] if entry["name"] == "lerobot"]
        installed = json.loads(distribution("lerobot").read_text("direct_url.json") or "{}")
        if (len(sources) != 1 or "#" not in sources[0]
                or installed.get("vcs_info", {}).get("commit_id") != sources[0].rsplit("#", 1)[1]):
            raise VLAError("LEROBOT_REVISION_MISMATCH", "installed LeRobot differs from pinned OpenPI uv.lock")
        try:
            files = [path for path in checkpoint.rglob("*") if path.is_file()]
            stats = checkpoint / "assets/physical-intelligence/libero/norm_stats.json"
            digest = sha256(stats.read_bytes()).hexdigest()
            if (len(files) != 16 or sum(path.stat().st_size for path in files) != 12_439_085_481
                    or digest != "b3a44bb2810436fb62917decaea58bd4d9110255df527dea21e8fd40c960bd84"):
                raise ValueError("LIBERO checkpoint inventory or normalization SHA256 mismatch")
            metadata = checkpoint / "params/_METADATA"
            audit = {"path": str(checkpoint), "file_count": len(files), "bytes": 12_439_085_481,
                     "norm_stats_sha256": digest, "params_metadata_sha256": sha256(metadata.read_bytes()).hexdigest()}
        except Exception as exc:
            raise VLAError("CHECKPOINT_MISMATCH", str(exc)) from exc
        if not (data_home / "big_vision" / "paligemma_tokenizer.model").is_file():
            raise VLAError("TOKENIZER_MISSING", "official tokenizer cache unavailable")
        os.environ["OPENPI_DATA_HOME"] = str(data_home)
        os.environ.setdefault("XLA_PYTHON_CLIENT_PREALLOCATE", "false")
        try:
            import jax
            import openpi
            from openpi.policies import policy_config
            from openpi.training import config as openpi_config
            from openpi import transforms
            if not Path(openpi.__file__).resolve().is_relative_to(checkout / "src"):
                raise VLAError("OPENPI_REVISION_MISMATCH", "imported OpenPI is not the pinned checkout")
            if not any(device.platform == "gpu" for device in jax.devices()):
                raise VLAError("GPU_UNAVAILABLE", "JAX CUDA GPU unavailable")
            began = perf_counter()
            train_config = openpi_config.get_config("pi05_libero")
            if (train_config.model.action_horizon, train_config.model.action_dim,
                    train_config.model.discrete_state_input) != (10, 32, False):
                raise VLAError("MODEL_ACTION_MISMATCH", "official LIBERO model config changed")
            policy = policy_config.create_trained_policy(train_config, checkpoint)
            normalizers = [item for item in policy._input_transform.transforms if isinstance(item, transforms.Normalize)]
            unnormalizers = [item for item in policy._output_transform.transforms if isinstance(item, transforms.Unnormalize)]
            if (len(normalizers) != 1 or len(unnormalizers) != 1
                    or not normalizers[0].use_quantiles or not unnormalizers[0].use_quantiles
                    or set(normalizers[0].norm_stats) != {"state", "actions"}
                    or set(unnormalizers[0].norm_stats) != {"state", "actions"}):
                raise VLAError("NORMALIZATION_MISMATCH", "official LIBERO quantile transforms absent")
            self.policy = policy
            self.identity = self.identity.model_copy(update={"checkpoint_revision": audit["params_metadata_sha256"]})
            self.runtime_info = {"model_load_s": perf_counter() - began, "jax_version": jax.__version__,
                "jax_devices": [str(device) for device in jax.devices()], "checkpoint": audit,
                "openpi_source": str(Path(openpi.__file__).resolve()), "model_config": "pi05_libero",
                "normalization": "checkpoint_quantile_state_and_action", "diagnostic_state": "eight_zero_values_not_panda_or_jetrover_state",
                "native_action_shape": [10, 7], "execution_enabled": False}
            self.model_loaded = self.gpu_loaded = True
        except VLAError:
            raise
        except Exception as exc:
            raise VLAError("MODEL_LOAD_FAILED", "official π₀.₅-LIBERO load failed: " + str(exc)) from exc

    def reset(self, context=None, reason="session_change"):
        if self.camera:
            self.camera.reset()
        self.runtime_info = {**self.runtime_info, "last_reset_reason": reason}

    def predict(self, observation):
        if not self.model_loaded or self.policy is None:
            raise VLAError("POLICY_NOT_READY", "π₀.₅-LIBERO has not loaded")
        if not isinstance(observation, ResearchObservation):
            raise VLAError("DIAGNOSTIC_ONLY", "LIBERO actions have no JetRover execution mapping")
        import numpy as np
        binding = self.camera.bind(observation)
        frame = {**binding.images, "observation/state": np.zeros(8, dtype=np.float32),
                 "prompt": observation.instruction}
        try:
            processed = self.policy._input_transform(dict(frame))
            masks = {name: bool(value) for name, value in processed["image_mask"].items()}
            if masks != {"base_0_rgb": True, "left_wrist_0_rgb": True, "right_wrist_0_rgb": False}:
                raise VLAError("CAMERA_MAPPING_UNKNOWN", "official LIBERO image masks changed")
            began = perf_counter()
            result = self.policy.infer(frame)
            actions = np.asarray(result["actions"])
        except VLAError:
            raise
        except Exception as exc:
            raise VLAError("MODEL_INFERENCE_FAILED", "official LIBERO inference failed: " + str(exc)) from exc
        if actions.shape != (10, 7):
            raise VLAError("MODEL_ACTION_MISMATCH", "official LIBERO must return complete [10,7]")
        if not np.isfinite(actions).all():
            raise VLAError("MODEL_ACTION_NONFINITE", "LIBERO returned NaN or Inf")
        elapsed = perf_counter() - began
        self.genuine_inference_verified = True
        self.runtime_info = {**self.runtime_info, "last_inference_s": elapsed,
                             "last_official_model_ms": result["policy_timing"]["infer_ms"],
                             "last_camera_mode": binding.provenance["camera_mode"]}
        spec = self.settings.native_spec
        return PolicyActionChunk(**identity_fields(observation), action_id=str(uuid4()), policy=self.identity,
            native_action_space=spec.space_id, channel_names=spec.channels, units=spec.units,
            semantics="unknown", shape=[10, 7], values=actions.tolist(),
            time_offsets_s=[spec.step_s * (index + 1) for index in range(10)],
            horizon=NativeHorizon(generated=10, transmitted=10), inference_duration_s=elapsed,
            synthetic=False, research_metadata={"offline_only": True, "execution_enabled": False,
                "camera": binding.provenance, "image_masks": masks,
                "state_source": "synthetic_diagnostic_zero_8d_not_real_panda_or_jetrover",
                "time_offsets_source": "research_only_20hz_evaluation_assumption_training_interval_unknown",
                "training_action_interval_verified": False,
                "checkpoint_norm_stats_sha256": self.runtime_info["checkpoint"]["norm_stats_sha256"]})

    def close(self):
        self.policy = None
        self.model_loaded = self.gpu_loaded = self.genuine_inference_verified = False
