from __future__ import annotations

from py_airglove_sdk.core.types import HandPose, InputSample
from py_airglove_sdk.retarget import HandRetargeter as _PyRetargeter

from .types import HandSample, check_side


class HandRetargeter:
    """Human hand to robot joint angles, by ``py_airglove_sdk`` (``config`` is a ``dex:`` name)."""

    def __init__(self, config: str, side: str, **kwargs):
        self.side = check_side(side)
        self._retargeter = _PyRetargeter(config, side=side, **kwargs)

    @property
    def joint_names(self) -> list[str]:
        return self._retargeter.joint_names

    def compute(self, sample: HandSample | None) -> dict[str, float] | None:
        """Return joint angles [rad] by name, or None when there is nothing to solve."""
        if sample is None:
            self._retargeter.compute(InputSample())
            return None
        hand = HandPose(xr_joints=sample.joints, xr_valid=sample.valid, tracked=True)
        command = self._retargeter.compute(InputSample(hand=hand, tracked=True))
        if self._retargeter.last_failure is not None:
            return None
        return dict(zip(command.joint_names, command.joint_angles.tolist(), strict=True))
