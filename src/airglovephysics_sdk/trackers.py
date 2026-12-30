"""Where the wrists are, from VIVE Trackers or VR controllers.

    python -m airglovephysics_sdk.trackers    # list what SteamVR sees
"""

from __future__ import annotations

import time

import numpy as np
from scipy.spatial.transform import Rotation

from .types import SIDES, Pose, check_side
from .wrist import heading

# OpenVR is X right, Y up, -Z forward.
_FROM_OPENVR = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
_MIN_HAND_GAP = 0.15  # [m]


class SteamVRTracker:
    """Wrist poses from SteamVR: VIVE Trackers, and Quest or other controllers.

    SteamVR must be running already. A device is used for a side when SteamVR has it as that hand:
    controllers always, VIVE Trackers with the role "Held in Hand". A serial number in ``left`` or
    ``right`` picks a device whatever its role.

    ``read`` gives poses whose X axis is the wearer's forward direction once ``align`` was called
    with the hands held forward.
    """

    def __init__(self, left: str | None = None, right: str | None = None, system=None):
        try:
            import openvr
        except ImportError as error:
            raise RuntimeError("SteamVR needs the [steamvr] extra: pip install openvr") from error
        self._vr = openvr
        self._owns_system = system is None
        if system is None:
            try:
                # Background: join a running SteamVR, never start it.
                system = openvr.init(openvr.VRApplication_Background)
            except openvr.error_code.InitError as error:
                raise RuntimeError(
                    f"no connection to SteamVR ({type(error).__name__}). Start SteamVR first."
                ) from error
        self._system = system
        self._serials = {"left": left, "right": right}
        self._index: dict[str, int | None] = dict.fromkeys(SIDES)
        self._next_search = 0.0
        self._forward = Rotation.identity()

    def devices(self) -> list[dict[str, str]]:
        """Return class, serial, model, hand and tracking state of every connected device."""
        if self._system is None:
            return []
        vr = self._vr
        kinds = {vr.TrackedDeviceClass_HMD: "headset",
                 vr.TrackedDeviceClass_Controller: "controller",
                 vr.TrackedDeviceClass_GenericTracker: "tracker",
                 vr.TrackedDeviceClass_TrackingReference: "base station"}
        poses = self._poses()
        return [{"kind": kinds.get(self._system.getTrackedDeviceClass(i), "other"),
                 "serial": self._text(i, vr.Prop_SerialNumber_String),
                 "model": self._text(i, vr.Prop_ModelNumber_String),
                 "hand": self._hand(i) or "-",
                 "state": "tracked" if self._pose(poses, i) is not None else "not tracked"}
                for i in range(vr.k_unMaxTrackedDeviceCount)
                if self._system.isTrackedDeviceConnected(i)]

    def read(self, side: str) -> Pose | None:
        """Return the device pose of a hand now, or None while it is not tracked."""
        return self._read(self._poll(), check_side(side))

    def align(self) -> str | None:
        """Take the direction the wearer faces as X. Returns what told it, or None if nothing did.

        That is the headset while it is worn, else the two hands held out side by side. With one
        hand and no headset the forward direction of SteamVR's room setup stays.
        """
        self._forward = Rotation.identity()
        poses = self._poll()
        if poses is None:
            return None
        vr = self._vr
        hmd = self._pose(poses, vr.k_unTrackedDeviceIndex_Hmd)
        worn = self._system.getTrackedDeviceActivityLevel(vr.k_unTrackedDeviceIndex_Hmd)
        left, right = (self._read(poses, side) for side in SIDES)
        if hmd is not None and worn == vr.k_EDeviceActivityLevel_UserInteraction:
            yaw, source = heading(hmd.rotation), "headset"
        elif left is not None and right is not None and np.linalg.norm(
                (left.position - right.position)[:2]) > _MIN_HAND_GAP:
            x, y, _ = left.position - right.position
            yaw, source = np.arctan2(-x, y), "hands"
        elif left is not None or right is not None:
            yaw, source = 0.0, "room"
        else:
            return None
        self._forward = Rotation.from_rotvec([0.0, 0.0, -yaw])
        return source

    def close(self) -> None:
        if self._system is not None and self._owns_system:
            self._vr.shutdown()
        self._system = None

    def __enter__(self) -> SteamVRTracker:
        return self

    def __exit__(self, *_) -> None:
        self.close()

    def _poll(self):
        """Return the device poses, or None when SteamVR has gone."""
        if self._system is None:
            return None
        event = self._vr.VREvent_t()
        while self._system.pollNextEvent(event):
            if event.eventType == self._vr.VREvent_Quit:
                # SteamVR kills programs that stay connected while it closes.
                self._system.acknowledgeQuit_Exiting()
                self.close()
                return None
        if time.monotonic() >= self._next_search:
            self._next_search = time.monotonic() + 1.0
            self._index = {side: self._find(side) for side in SIDES}
        return self._poses()

    def _poses(self):
        poses = (self._vr.TrackedDevicePose_t * self._vr.k_unMaxTrackedDeviceCount)()
        self._system.getDeviceToAbsoluteTrackingPose(
            self._vr.TrackingUniverseStanding, 0.0, poses)
        return poses

    def _read(self, poses, side: str) -> Pose | None:
        index = self._index[side]
        pose = None if poses is None or index is None else self._pose(poses, index)
        if pose is None:
            return None
        return Pose(self._forward.apply(pose.position), self._forward * pose.rotation)

    def _pose(self, poses, index: int) -> Pose | None:
        pose = poses[index]
        # Out of range SteamVR goes on guessing, and the guess drifts away.
        if not pose.bPoseIsValid or pose.eTrackingResult != self._vr.TrackingResult_Running_OK:
            return None
        matrix = np.array([list(row) for row in pose.mDeviceToAbsoluteTracking.m], dtype=float)
        return Pose(_FROM_OPENVR @ matrix[:, 3],
                    Rotation.from_matrix(_FROM_OPENVR @ matrix[:, :3] @ _FROM_OPENVR.T))

    def _find(self, side: str) -> int | None:
        wanted = self._serials[side]
        for i in range(1, self._vr.k_unMaxTrackedDeviceCount):
            if not self._system.isTrackedDeviceConnected(i):
                continue
            if wanted is None:
                if self._hand(i) == side:
                    return i
            elif self._text(i, self._vr.Prop_SerialNumber_String) == wanted:
                return i
        return None

    def _hand(self, index: int) -> str | None:
        role = self._system.getControllerRoleForTrackedDeviceIndex(index)
        return {self._vr.TrackedControllerRole_LeftHand: "left",
                self._vr.TrackedControllerRole_RightHand: "right"}.get(role)

    def _text(self, index: int, prop: int) -> str:
        try:
            return self._system.getStringTrackedDeviceProperty(index, prop)
        except self._vr.error_code.TrackedPropertyError:
            return ""


def main() -> None:
    try:
        tracker = SteamVRTracker()
    except RuntimeError as error:
        raise SystemExit(str(error)) from None
    with tracker:
        print(f"{'kind':13}{'hand':7}{'state':13}{'serial':20}model")
        for d in tracker.devices():
            print(f"{d['kind']:13}{d['hand']:7}{d['state']:13}{d['serial']:20}{d['model']}")


if __name__ == "__main__":
    main()
