from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation

from .types import Pose

_STEEP = np.sin(np.radians(60.0))


def heading(wrist: Rotation) -> float:
    """Return the horizontal direction the hand points in [rad], counter-clockwise from X."""
    facing = wrist.apply([1.0, 0.0, 0.0])
    if abs(facing[2]) > _STEEP:
        # Near vertical the fingers have no stable heading; the back or the palm of the hand does.
        facing = wrist.apply([0.0, 0.0, 1.0]) * -np.sign(facing[2])
    return float(np.arctan2(facing[1], facing[0]))


class WristFollower:
    """Turns a real wrist into a robot wrist target.

    The glove knows how the hand is turned but not where it is, and its heading has no reference.
    ``reset`` takes the current hand as pointing forward at ``home``. The position comes from a
    tracker the caller owns (VR controller, Vive, motion capture); without one the hand stays at
    ``home`` and only turns.
    """

    def __init__(self, home: Pose | None = None, scale: float = 1.0,
                 max_speed: float = 2.0, max_turn: float = np.radians(720.0)):
        self.home = home or Pose()
        self.scale = scale
        self.max_speed = max_speed
        self.max_turn = max_turn
        self.engaged = True
        self.target = Pose(self.home.position.copy(), self.home.rotation)
        self._glove_yaw: Rotation | None = None
        self._tracker_mount: Rotation | None = None
        self._anchor: tuple[np.ndarray, np.ndarray] | None = None
        self._reset = False
        self._returning = False

    def reset(self) -> None:
        """Take the hand of the next update as the new reference and return to ``home``."""
        self._reset = True

    def engage(self, on: bool = True) -> None:
        """Let go of the robot wrist (False) or take it again from where it is (True)."""
        self.engaged = on
        self._anchor = None

    def update(self, dt: float, glove_rotation: Rotation | None = None,
               tracker: Pose | None = None) -> Pose:
        """Advance ``target`` by ``dt`` seconds. Pass None for whatever is not tracked right now.

        ``tracker`` is in a world whose X axis is the wearer's forward direction.
        """
        if self._reset and (glove_rotation is not None or tracker is not None):
            self._reset = False
            self.engaged = True
            self._glove_yaw = self._tracker_mount = None
            self._anchor = None if tracker is None else (tracker.position, self.home.position)
            self._returning = tracker is None
        if glove_rotation is not None and self._glove_yaw is None:
            self._glove_yaw = Rotation.from_rotvec([0.0, 0.0, -heading(glove_rotation)])
        if tracker is not None and self._tracker_mount is None:
            self._tracker_mount = tracker.rotation.inv()
        if not self.engaged:
            return self.target

        if glove_rotation is not None:
            self._turn(self.home.rotation * self._glove_yaw * glove_rotation, dt)
        elif tracker is not None:
            self._turn(self.home.rotation * tracker.rotation * self._tracker_mount, dt)

        if tracker is not None:
            if self._anchor is None:
                self._anchor = (tracker.position, self.target.position)
            start, origin = self._anchor
            moved = self.home.rotation.apply(np.subtract(tracker.position, start))
            self._move(origin + self.scale * moved, dt)
        else:
            # A tracker that comes back elsewhere continues from the current target.
            self._anchor = None
            if self._returning:
                self._move(self.home.position, dt)
        return self.target

    def _move(self, goal: np.ndarray, dt: float) -> None:
        step = goal - self.target.position
        distance = np.linalg.norm(step)
        limit = self.max_speed * dt
        self.target.position = self.target.position + step * min(1.0, limit / max(distance, 1e-12))

    def _turn(self, goal: Rotation, dt: float) -> None:
        step = (goal * self.target.rotation.inv()).as_rotvec()
        angle = np.linalg.norm(step)
        limit = self.max_turn * dt
        turn = Rotation.from_rotvec(step * min(1.0, limit / max(angle, 1e-12)))
        self.target.rotation = turn * self.target.rotation
