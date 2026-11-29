"""Deterministic area-uniform sampling for the verified sorting arc."""

from dataclasses import dataclass
import math
import random

COLORS = ('red', 'green', 'blue')
SEED = 20261129
RADII_M = (.140, .155)
AZIMUTH_DEG = (50., 120.)


@dataclass(frozen=True)
class Sample:
    x: float
    y: float
    z: float
    color: str
    basket: tuple[float, float] | None


class SortingSampler:
    def __init__(self, baskets, seed=SEED):
        self.rng = random.Random(seed)
        self.baskets = dict(baskets)

    def draw(self):
        low, high = RADII_M
        radius = math.sqrt(self.rng.uniform(low**2, high**2))
        angle = math.radians(self.rng.uniform(*AZIMUTH_DEG))
        color = self.rng.choice(COLORS)
        target = self.baskets.get(color)
        return Sample(radius * math.cos(angle), radius * math.sin(angle), .050, color,
                      tuple(target) if target is not None else None)
