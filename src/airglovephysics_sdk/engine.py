from __future__ import annotations

from collections.abc import Mapping, Sequence
from typing import Protocol, runtime_checkable

import numpy as np

from .types import Pose


@runtime_checkable
class EngineHand(Protocol):
    """A robot hand living in a physics engine. One implementation per engine.

    The caller owns the scene and steps it. ``set_target`` is called before a step,
    ``finger_forces`` after it.
    """

    joint_names: Sequence[str]

    def joint_positions(self) -> dict[str, float]:
        """Return the measured joint angles [rad]."""

    def wrist_pose(self) -> Pose:
        """Return the measured wrist pose in the world."""

    def set_target(self, joints: Mapping[str, float], wrist: Pose) -> None:
        """Drive the hand towards joint angles [rad] and a wrist pose."""

    def finger_forces(self) -> np.ndarray:
        """Return the contact force [N] on each finger, thumb to little."""
