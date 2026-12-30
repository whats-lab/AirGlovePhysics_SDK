from __future__ import annotations

from collections.abc import Sequence

import numpy as np

from .types import FINGERS


class HapticMapper:
    """Contact force [N] per finger to glove strength 0 (off) .. 3 (strong).

    A level turns on at its threshold and off at ``release`` times it, so a force hovering around a
    threshold does not make the glove chatter.
    """

    def __init__(self, thresholds: Sequence[float] = (0.2, 1.5, 5.0), release: float = 0.6):
        self._on = np.asarray(thresholds, dtype=float)
        if self._on.shape != (3,) or self._on[0] <= 0 or (np.diff(self._on) <= 0).any():
            raise ValueError("thresholds must be three increasing positive forces")
        if not 0.0 < release <= 1.0:
            raise ValueError("release must be in (0, 1]")
        self._off = self._on * release
        self._levels = np.zeros(len(FINGERS), dtype=int)

    def update(self, forces: Sequence[float]) -> list[int]:
        forces = np.nan_to_num(np.asarray(forces, dtype=float), nan=0.0, posinf=0.0, neginf=0.0)
        if forces.shape != (len(FINGERS),):
            raise ValueError(f"expected {len(FINGERS)} forces, got shape {forces.shape}")
        reached = (forces[:, None] >= self._on).sum(axis=1)
        held = (forces[:, None] >= self._off).sum(axis=1)
        self._levels = np.clip(self._levels, reached, held)
        return self._levels.tolist()

    def reset(self) -> None:
        self._levels[:] = 0
