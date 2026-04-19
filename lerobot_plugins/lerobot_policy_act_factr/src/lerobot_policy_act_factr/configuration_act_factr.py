from dataclasses import dataclass, field
from lerobot.configs.policies import PreTrainedConfig
from lerobot.policies.act.configuration_act import ACTConfig
from lerobot.optim.optimizers import AdamWConfig
from lerobot.optim.schedulers import CosineDecayWithWarmupSchedulerConfig


@dataclass
class ACTFACTRConfig(ACTConfig):
    """
    ACT policy configuration extended with FACTR (force + curriculum).
    Inherits all ACT defaults from `ACTConfig` and only adds FACTR-specific options.
    """

    # ── Force (FACTR) ─────────────────────────────────────────────────────────
    use_force: bool = False
    force_dim: int = 7
    force_encoder_hidden_dim: int = 256
    force_obs_key: str = "observation.force"

    # ── Curriculum ────────────────────────────────────────────────────────────
    factr_enabled: bool = False
    factr_operator: str = "gaussian_blur"
    factr_scheduler: str = "linear"
    factr_start_intensity: float = 1.0
    factr_end_intensity: float = 0.0
    factr_total_steps: int = 100_000
    factr_image_keys: list[str] = field(default_factory=lambda: ["observation.images.top"])
    factr_step_milestones: list[float] = field(default_factory=lambda: [0.0, 0.5, 0.8, 1.0])
    factr_step_intensities: list[float] = field(default_factory=lambda: [1.0, 0.5, 0.1, 0.0])

    def __post_init__(self):
        super().__post_init__()
        if self.n_action_steps > self.chunk_size:
            raise ValueError("n_action_steps cannot exceed chunk_size")
        if self.use_force and self.force_dim <= 0:
            raise ValueError("force_dim must be > 0 when use_force=True")

    def validate_features(self) -> None:
        # Use ACTConfig.validate_features behavior but add a stricter requirement for our plugin
        super().validate_features()
        if self.action_feature is None:
            raise ValueError("ACTFACTRPolicy requires 'action' in output_features.")

    def get_optimizer_preset(self) -> AdamWConfig:
        return AdamWConfig(lr=self.optimizer_lr, weight_decay=self.optimizer_weight_decay)

    def get_scheduler_preset(self):
        return CosineDecayWithWarmupSchedulerConfig(
            peak_lr=self.optimizer_lr,
            decay_lr=self.optimizer_lr / 10,
            num_warmup_steps=100,
            num_decay_steps=self.factr_total_steps,
        )


# Register subclass but avoid raising if already registered (idempotent on re-import)
try:
    PreTrainedConfig.register_subclass("act_factr")(ACTFACTRConfig)
except ValueError:
    pass
