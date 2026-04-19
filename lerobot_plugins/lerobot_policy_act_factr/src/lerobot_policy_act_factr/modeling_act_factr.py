import torch
from typing import Any

from lerobot.policies.act.modeling_act import ACTPolicy

from .configuration_act_factr import ACTFACTRConfig
from .factr.force_encoder import ForceEncoder
from .factr.curriculum_operators import apply_operator
from .factr.curriculum_schedulers import build_scheduler


class ACTFACTRPolicy(ACTPolicy):
    """
    ACT policy with FACTR: Force-Attending Curriculum Training.
    """

    config_class = ACTFACTRConfig
    name = "act_factr"

    def __init__(self, config: ACTFACTRConfig, dataset_stats: dict[str, Any] = None, **kwargs):
        # Accept and forward arbitrary keyword args from the policy factory (e.g. dataset_meta)
        super().__init__(config, **kwargs)
        self.config = config

        # Force encoder (optional)
        if config.use_force:
            self.force_encoder = ForceEncoder(
                force_dim=config.force_dim,
                output_dim=config.dim_model,
                hidden_dim=config.force_encoder_hidden_dim,
            )
        else:
            self.force_encoder = None

        # Curriculum scheduler
        if config.factr_enabled:
            scheduler_kwargs = {}
            if config.factr_scheduler == "step":
                scheduler_kwargs = {
                    "milestones": config.factr_step_milestones,
                    "intensities": config.factr_step_intensities,
                }
            else:
                scheduler_kwargs = {
                    "start": config.factr_start_intensity,
                    "end": config.factr_end_intensity,
                }
            self._factr_scheduler = build_scheduler(config.factr_scheduler, **scheduler_kwargs)
        else:
            self._factr_scheduler = None

        # Global step counter for curriculum scheduling (registered as buffer)
        self.register_buffer("_global_step", torch.tensor(0, dtype=torch.long))

    def set_training_step(self, step: int) -> None:
        self._global_step.fill_(step)

    def _apply_curriculum(self, batch: dict[str, torch.Tensor]) -> dict[str, torch.Tensor]:
        if self._factr_scheduler is None:
            return batch

        intensity = self._factr_scheduler.get_intensity(
            step=int(self._global_step.item()),
            total_steps=self.config.factr_total_steps,
        )

        if intensity <= 0.0:
            return batch

        batch = dict(batch)
        for key in self.config.factr_image_keys:
            if key in batch:
                batch[key] = apply_operator(
                    images=batch[key],
                    operator=self.config.factr_operator,
                    intensity=intensity,
                )
        return batch

    def forward(self, batch: dict[str, torch.Tensor]) -> dict[str, torch.Tensor]:
        # Apply curriculum corruption during training only
        if self.training and self.config.factr_enabled:
            batch = self._apply_curriculum(batch)

        # Increment internal step counter when training
        if self.training:
            self._global_step.add_(1)

        # Simple force-conditioning via concatenation to state (Option 3)
        if self.config.use_force and self.config.force_obs_key in batch:
            force = batch[self.config.force_obs_key]
            state_key = "observation.state"
            if state_key in batch:
                qpos = batch[state_key]
                batch = dict(batch)
                batch[state_key] = torch.cat([qpos, force], dim=-1)

        return super().forward(batch)

    def select_action(self, batch: dict[str, torch.Tensor]) -> torch.Tensor:
        return super().select_action(batch)
