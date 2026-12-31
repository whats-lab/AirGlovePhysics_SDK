"""Data passed between the parts of the SDK.

World and wrist poses are right-handed, metres, X forward, Y left, Z up. A wrist pose points X
along the fingers, Y to the left of the hand and Z out of the back of the hand, for both hands.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.spatial.transform import Rotation

FINGERS = ("thumb", "index", "middle", "ring", "little")
SIDES = ("left", "right")


def check_side(side: str) -> str:
    if side not in SIDES:
        raise ValueError(f"side must be 'left' or 'right', got {side!r}")
    return side


@dataclass
class HandSample:
    """One glove reading.

    ``joints`` is (26, 8): OpenXR hand joints ``[qx qy qz qw px py pz radius]`` relative to the
    wrist. ``wrist_rotation`` is the back-of-hand sensor as a world rotation whose heading is
    arbitrary until :class:`~airglovephysics_sdk.WristFollower` aligns it, or None when the
    glove sent none.
    """

    joints: np.ndarray
    valid: np.ndarray
    age: float
    wrist_rotation: Rotation | None = None


@dataclass
class Pose:
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))
    rotation: Rotation = field(default_factory=Rotation.identity)
