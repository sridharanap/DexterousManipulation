import torch
import torch.nn as nn


class ForceEncoder(nn.Module):
    """
    Encodes a per-timestep force/torque vector into a single transformer token.

    Args:
        force_dim:   Number of force/torque channels (e.g. 7 for Franka joint torques)
        output_dim:  Must match the ACT transformer's d_model (default 512)
        hidden_dim:  Hidden size of the 2-layer MLP
    """

    def __init__(self, force_dim: int, output_dim: int, hidden_dim: int = 256):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(force_dim, hidden_dim),
            nn.ReLU(),
            nn.Linear(hidden_dim, output_dim),
        )
        # Learned positional embedding for the force token slot
        self.pos_embed = nn.Parameter(torch.zeros(1, 1, output_dim))
        nn.init.trunc_normal_(self.pos_embed, std=0.02)

    def forward(self, force: torch.Tensor) -> torch.Tensor:
        """
        Args:
            force: (B, force_dim) — force observation for current timestep
        Returns:
            token: (B, 1, output_dim) — ready to concat with ACT's token sequence
        """
        token = self.net(force)           # (B, output_dim)
        token = token.unsqueeze(1)        # (B, 1, output_dim)
        token = token + self.pos_embed    # add positional embedding
        return token
