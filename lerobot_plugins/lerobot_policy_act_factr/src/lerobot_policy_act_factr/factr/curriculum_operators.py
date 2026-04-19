import torch
import torch.nn.functional as F
from torchvision.transforms.functional import gaussian_blur


def apply_gaussian_blur(images: torch.Tensor, intensity: float, max_kernel_size: int = 31) -> torch.Tensor:
    """Blur images. intensity=1.0 → max blur; intensity=0.0 → no-op."""
    if intensity <= 0.0:
        return images
    k = max(3, int(intensity * max_kernel_size))
    k = k if k % 2 == 1 else k + 1
    sigma = intensity * (max_kernel_size / 6.0)
    return gaussian_blur(images, kernel_size=[k, k], sigma=[sigma, sigma])


def apply_downsample_upsample(images: torch.Tensor, intensity: float, min_scale: float = 0.1) -> torch.Tensor:
    """Downsample then upsample images. intensity=1.0 → max degradation; intensity=0.0 → no-op."""
    if intensity <= 0.0:
        return images
    original_h, original_w = images.shape[-2], images.shape[-1]
    scale = 1.0 - intensity * (1.0 - min_scale)
    scale = max(min_scale, scale)
    small_h = max(1, int(original_h * scale))
    small_w = max(1, int(original_w * scale))
    small = F.interpolate(images, size=(small_h, small_w), mode="bilinear", align_corners=False)
    return F.interpolate(small, size=(original_h, original_w), mode="bilinear", align_corners=False)


def apply_latent_dropout(features: torch.Tensor, intensity: float) -> torch.Tensor:
    """Dropout on CNN feature maps. intensity=1.0 → p=max_drop; intensity=0.0 → no-op.
    Only active when the model is in training mode — caller is responsible for the guard.
    """
    if intensity <= 0.0:
        return features
    return F.dropout(features, p=intensity, training=True)


def apply_operator(images: torch.Tensor, operator: str, intensity: float, **kwargs) -> torch.Tensor:
    """Dispatch to the correct operator by name."""
    if operator == "gaussian_blur":
        return apply_gaussian_blur(images, intensity, **kwargs)
    elif operator == "downsample_upsample":
        return apply_downsample_upsample(images, intensity, **kwargs)
    elif operator == "latent_dropout":
        return apply_latent_dropout(images, intensity, **kwargs)
    else:
        raise ValueError(f"Unknown operator: {operator}")
