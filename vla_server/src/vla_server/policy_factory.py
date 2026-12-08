"""Configuration selects a policy; optional frameworks stay lazy."""
from .config import PolicyConfig


def create_policy(config: PolicyConfig):
    if config.type == "mock":
        from .policies.mock import HoldPositionPolicy
        return HoldPositionPolicy()
    if config.type == "fake":
        from .policies.fake import FakeNativePolicy
        return FakeNativePolicy(config)
    if config.type == "pi05":
        from .policies.pi05 import Pi05PolicyAdapter
        return Pi05PolicyAdapter(config)
    if config.type == "pi05_libero":
        from .policies.pi05_libero import Pi05LiberoPolicyAdapter
        return Pi05LiberoPolicyAdapter(config)
    from .policies.smolvla import SmolVLAPolicyAdapter
    return SmolVLAPolicyAdapter(config)
