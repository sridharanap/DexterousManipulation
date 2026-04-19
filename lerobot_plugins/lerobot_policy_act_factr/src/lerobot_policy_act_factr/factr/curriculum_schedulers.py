import math
from abc import ABC, abstractmethod


class CurriculumScheduler(ABC):
    @abstractmethod
    def get_intensity(self, step: int, total_steps: int) -> float: ...


class LinearScheduler(CurriculumScheduler):
    def __init__(self, start: float = 1.0, end: float = 0.0):
        self.start = start
        self.end = end

    def get_intensity(self, step: int, total_steps: int) -> float:
        progress = min(step / max(total_steps, 1), 1.0)
        return self.start + (self.end - self.start) * progress


class CosineScheduler(CurriculumScheduler):
    def __init__(self, start: float = 1.0, end: float = 0.0):
        self.start = start
        self.end = end

    def get_intensity(self, step: int, total_steps: int) -> float:
        progress = min(step / max(total_steps, 1), 1.0)
        cosine_factor = 0.5 * (1.0 + math.cos(math.pi * progress))
        return self.end + (self.start - self.end) * cosine_factor


class StepScheduler(CurriculumScheduler):
    def __init__(self, milestones: list[float], intensities: list[float]):
        assert len(milestones) == len(intensities)
        self.milestones = milestones
        self.intensities = intensities

    def get_intensity(self, step: int, total_steps: int) -> float:
        progress = min(step / max(total_steps, 1), 1.0)
        result = self.intensities[-1]
        for milestone, intensity in zip(self.milestones, self.intensities):
            if progress >= milestone:
                result = intensity
        return result


def build_scheduler(scheduler_type: str, **kwargs) -> CurriculumScheduler:
    registry = {
        "linear": LinearScheduler,
        "cosine": CosineScheduler,
        "step": StepScheduler,
    }
    if scheduler_type not in registry:
        raise ValueError(f"Unknown scheduler: {scheduler_type}. Choose from {list(registry)}")
    return registry[scheduler_type](**kwargs)
