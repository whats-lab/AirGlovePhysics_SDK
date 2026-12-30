from __future__ import annotations

import time
from collections.abc import Sequence

import numpy as np
from airgloveclient_sdk import Client, Side
from scipy.spatial.transform import Rotation

from .types import FINGERS, HandSample, check_side

_SIDE = {"left": Side.LEFT, "right": Side.RIGHT}


def glove_rotation_to_world(quat_xyzw: Sequence[float]) -> Rotation:
    """Turn the glove's back-of-hand quaternion into an X forward, Y left, Z up rotation.

    Spine's axes are X along the fingers, Y to the right, Z out of the back of the hand, which is
    left-handed. Mirroring Y negates the X and Z parts of the quaternion.
    """
    x, y, z, w = quat_xyzw
    return Rotation.from_quat([-x, y, -z, w])


class GloveSource:
    """AirGlove through the Spine app. Arguments go to ``airgloveclient_sdk.Client``."""

    def __init__(self, client: Client | None = None, wrist_max_age: float = 0.2, **client_kwargs):
        if client is not None and client_kwargs:
            raise ValueError("pass either a client or client arguments, not both")
        self._client = Client(**client_kwargs) if client is None else client
        self._wrist_max_age = wrist_max_age

    @property
    def client(self) -> Client:
        return self._client

    def read(self, side: str) -> HandSample | None:
        frame = self._client.hand(_SIDE[check_side(side)])
        if frame is None:
            return None
        joints = np.column_stack([frame.orientations, frame.positions, frame.radii])
        wrist = self._client.wrist(_SIDE[side])
        rotation = None
        if wrist is not None and wrist.age_s < self._wrist_max_age:
            quat = np.asarray(wrist.orientation, dtype=float)
            if np.isfinite(quat).all() and np.linalg.norm(quat) > 0.5:
                rotation = glove_rotation_to_world(quat)
        return HandSample(joints, np.asarray(frame.valid, dtype=bool), frame.age_s, rotation)

    def send_haptics(self, side: str, levels: Sequence[int]) -> None:
        self._client.set_haptics(_SIDE[check_side(side)], [int(level) for level in levels])

    def close(self) -> None:
        self._client.close()

    def __enter__(self) -> GloveSource:
        return self

    def __exit__(self, *_) -> None:
        self.close()


class SyntheticSource:
    """A hand that opens and closes, for trying a scene without a glove.

    ``curl`` fixes the hand between 0 (open) and 1 (fist); None repeats the motion every
    ``period`` seconds of ``clock``. Haptics that would have gone to the glove are kept in
    ``haptics``.
    """

    def __init__(self, period: float = 3.0, curl: float | None = None, clock=time.monotonic):
        self.period = period
        self.curl = curl
        self.haptics: dict[str, list[int]] = {}
        self._clock = clock

    def read(self, side: str) -> HandSample:
        curl = self.curl
        if curl is None:
            curl = 0.5 - 0.5 * np.cos(2.0 * np.pi * self._clock() / self.period)
        joints = synthetic_joints(check_side(side), curl)
        return HandSample(joints, np.ones(26, dtype=bool), 0.0, Rotation.identity())

    def send_haptics(self, side: str, levels: Sequence[int]) -> None:
        self.haptics[check_side(side)] = [int(level) for level in levels]

    def close(self) -> None:
        pass


# Right hand, OpenXR wrist axes: X right, Y out of the back of the hand, -Z along the fingers.
_KNUCKLES = {
    "index": ((-0.024, 0.0, -0.092), (0.042, 0.025, 0.022)),
    "middle": ((-0.002, 0.0, -0.095), (0.046, 0.029, 0.023)),
    "ring": ((0.018, 0.0, -0.088), (0.043, 0.027, 0.023)),
    "little": ((0.036, 0.0, -0.079), (0.034, 0.020, 0.021)),
}
_THUMB = ((-0.025, -0.012, -0.028), (0.044, 0.033, 0.026))


def synthetic_joints(side: str, curl: float) -> np.ndarray:
    """Return OpenXR joints (26, 8) of an average hand curled from 0 (open) to 1 (fist)."""
    curl = float(np.clip(curl, 0.0, 1.0))
    rotations = [Rotation.identity(), Rotation.identity()]
    positions = [np.array([0.0, 0.0, -0.05]), np.zeros(3)]

    def chain(start, rotation, lengths, bends, axis):
        point = np.array(start, dtype=float)
        for length, bend in zip(lengths, bends, strict=True):
            rotation = rotation * Rotation.from_rotvec(bend * np.asarray(axis))
            rotations.append(rotation)
            positions.append(point)
            point = point + rotation.apply([0.0, 0.0, -length])
        rotations.append(rotation)
        positions.append(point)

    thumb_base = Rotation.from_euler("ZYX", [0.9, 0.75, -0.15])
    chain(_THUMB[0], thumb_base, _THUMB[1], curl * np.array([0.3, 0.6, 0.7]), (-1.0, 0.0, 0.0))
    for name in FINGERS[1:]:
        knuckle, lengths = _KNUCKLES[name]
        metacarpal = np.array([knuckle[0] * 0.6, 0.0, -0.03])
        rotations.append(Rotation.identity())
        positions.append(metacarpal)
        chain(knuckle, Rotation.identity(), lengths, curl * np.array([1.3, 1.5, 0.9]), (-1, 0, 0))

    joints = np.zeros((26, 8))
    joints[:, :4] = [r.as_quat() for r in rotations]
    joints[:, 4:7] = positions
    joints[:, 7] = 0.009
    if side == "left":
        joints[:, [1, 2, 4]] *= -1.0
    return joints
