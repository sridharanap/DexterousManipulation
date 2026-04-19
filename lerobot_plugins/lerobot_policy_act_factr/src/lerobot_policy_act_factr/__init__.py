"""lerobot_policy_act_factr: ACT + FACTR Force-Attending Curriculum Training."""

try:
    import lerobot  # noqa: F401
except ImportError:
    raise ImportError("lerobot must be installed. Run: pip install lerobot>=0.5.1")

from .configuration_act_factr import ACTFACTRConfig
from .modeling_act_factr import ACTFACTRPolicy
from .processor_act_factr import make_act_factr_pre_post_processors

__all__ = [
    "ACTFACTRConfig",
    "ACTFACTRPolicy",
    "make_act_factr_pre_post_processors",
]
