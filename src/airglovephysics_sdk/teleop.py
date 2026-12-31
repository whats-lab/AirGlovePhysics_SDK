from __future__ import annotations

import numpy as np

from .engine import EngineHand
from .haptics import HapticMapper
from .retarget import HandRetargeter
from .types import FINGERS, Pose, check_side
from .wrist import WristFollower


class HandTeleop:
    """Runs one hand: glove to robot before each physics step, contact to glove after it.

    ``source`` has ``read(side)`` and ``send_haptics(side, levels)``, like
    :class:`~airglovephysics_sdk.GloveSource`. When the glove goes quiet the robot fingers hold
    their last target and the haptics stop.

    Retargeting is the slowest part, about 3 ms a hand, and the glove has no new data for every
    physics step. It runs ``retarget_rate`` times per second; the steps between keep moving
    to its result.
    """

    def __init__(self, source, retargeter: HandRetargeter, hand: EngineHand, side: str,
                 wrist: WristFollower | None = None, haptics: HapticMapper | None = None,
                 max_age: float = 0.2, max_joint_speed: float = 12.0,
                 retarget_rate: float = 60.0):
        missing = set(retargeter.joint_names) - set(hand.joint_names)
        if missing:
            raise ValueError(f"the robot hand has no joints named {sorted(missing)}")
        self.side = check_side(side)
        self.source = source
        self.retargeter = retargeter
        self.hand = hand
        self.wrist = wrist or WristFollower(hand.wrist_pose())
        self.haptics = haptics or HapticMapper()
        self.max_age = max_age
        self.max_joint_speed = max_joint_speed
        self.retarget_period = 1.0 / retarget_rate
        self.tracked = False
        self.joint_target = hand.joint_positions()
        self.levels = [0] * len(FINGERS)
        self._goal: dict[str, float] | None = None
        self._until_retarget = 0.0
        self._sent: list[int] | None = None
        self._since_sent = 0.0
        self._dt = 0.0

    def before_step(self, dt: float, tracker: Pose | None = None) -> None:
        """Read the glove and set the robot target. ``tracker`` is the real wrist, if tracked."""
        if dt <= 0.0:
            raise ValueError("dt must be positive")
        self._dt = dt
        sample = self.source.read(self.side)
        if sample is not None and sample.age >= self.max_age:
            sample = None
        self.tracked = sample is not None

        self._until_retarget -= dt
        if sample is None:
            if self._goal is not None:
                self.retargeter.compute(None)
            self._goal = None
            self._until_retarget = 0.0
        elif self._until_retarget <= 1e-9:
            self._goal = self.retargeter.compute(sample) or self._goal
            self._until_retarget = max(0.0, self._until_retarget + self.retarget_period)
        if self._goal is not None:
            limit = self.max_joint_speed * dt
            for name, angle in self._goal.items():
                now = self.joint_target[name]
                self.joint_target[name] = now + float(np.clip(angle - now, -limit, limit))

        rotation = None if sample is None else sample.wrist_rotation
        wrist = self.wrist.update(dt, rotation, tracker)
        self.hand.set_target(self.joint_target, wrist)

    def after_step(self) -> None:
        """Read the contacts of the finished step and send the haptics."""
        if self.tracked:
            self.levels = self.haptics.update(self.hand.finger_forces())
        else:
            self.haptics.reset()
            self.levels = [0] * len(FINGERS)
        self._since_sent += self._dt
        # UDP can lose a packet, so the current state is repeated now and then.
        if self.levels != self._sent or self._since_sent >= 0.5:
            self._send(self.levels)

    def reset(self) -> None:
        """Take the current hand as pointing forward and bring the robot wrist home."""
        self.wrist.reset()

    def close(self) -> None:
        """Stop the glove. The source and the scene stay with the caller."""
        self.haptics.reset()
        self._send([0] * len(FINGERS))

    def _send(self, levels: list[int]) -> None:
        self.source.send_haptics(self.side, levels)
        self._sent = list(levels)
        self._since_sent = 0.0

    def __enter__(self) -> HandTeleop:
        return self

    def __exit__(self, *_) -> None:
        self.close()
