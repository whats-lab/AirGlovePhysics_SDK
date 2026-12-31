import numpy as np
import pytest
from scipy.spatial.transform import Rotation

openvr = pytest.importorskip("openvr")

from airglovephysics_sdk import Pose, WristFollower  # noqa: E402
from airglovephysics_sdk.trackers import SteamVRTracker  # noqa: E402

HMD, LEFT, RIGHT, SPARE = 0, 1, 2, 5


class FakeSystem:
    """SteamVR with a wearer standing at (1, 0, 2) and turned ``facing`` degrees to the left."""

    def __init__(self, facing=0.0):
        self.facing = Rotation.from_euler("Y", facing, degrees=True)
        self.local = {HMD: (0.0, 1.7, 0.0), LEFT: (-0.2, 1.2, -0.4), RIGHT: (0.2, 1.2, -0.4),
                      SPARE: (0.0, 0.0, 1.0)}
        self.turn = dict.fromkeys(self.local, Rotation.identity())
        self.result = dict.fromkeys(self.local, openvr.TrackingResult_Running_OK)
        self.roles = {LEFT: openvr.TrackedControllerRole_LeftHand,
                      RIGHT: openvr.TrackedControllerRole_RightHand}
        self.worn = True
        self.events = []
        self.acknowledged = False

    def isTrackedDeviceConnected(self, i):  # noqa: N802
        return i in self.local

    def getControllerRoleForTrackedDeviceIndex(self, i):  # noqa: N802
        return self.roles.get(i, openvr.TrackedControllerRole_Invalid)

    def getTrackedDeviceClass(self, i):  # noqa: N802
        return {HMD: openvr.TrackedDeviceClass_HMD,
                SPARE: openvr.TrackedDeviceClass_GenericTracker}.get(
                    i, openvr.TrackedDeviceClass_Controller)

    def getStringTrackedDeviceProperty(self, i, prop):  # noqa: N802
        if prop != openvr.Prop_SerialNumber_String:
            raise openvr.error_code.TrackedProp_UnknownProperty(i)
        return f"LHR-{i}"

    def getTrackedDeviceActivityLevel(self, i):  # noqa: N802
        return (openvr.k_EDeviceActivityLevel_UserInteraction if self.worn
                else openvr.k_EDeviceActivityLevel_Standby)

    def pollNextEvent(self, event):  # noqa: N802
        if not self.events:
            return False
        event.eventType = self.events.pop(0)
        return True

    def acknowledgeQuit_Exiting(self):  # noqa: N802
        self.acknowledged = True

    def getDeviceToAbsoluteTrackingPose(self, origin, seconds, poses):  # noqa: N802
        assert origin == openvr.TrackingUniverseStanding
        for i, local in self.local.items():
            position = self.facing.apply(local) + [1.0, 0.0, 2.0]
            matrix = np.column_stack([(self.facing * self.turn[i]).as_matrix(), position])
            for row in range(3):
                for column in range(4):
                    poses[i].mDeviceToAbsoluteTracking.m[row][column] = matrix[row, column]
            poses[i].bPoseIsValid = True
            poses[i].eTrackingResult = self.result[i]
        return poses


def test_axes():
    system = FakeSystem()
    tracker = SteamVRTracker(system=system)
    # 0.2 m left, 1.2 m up and 0.4 m ahead of someone at x=1, z=2 in OpenVR.
    assert np.allclose(tracker.read("left").position, [-1.6, -0.8, 1.2], atol=1e-6)
    system.turn[LEFT] = Rotation.from_euler("Y", 30, degrees=True)  # to the left
    assert np.allclose(tracker.read("left").rotation.as_euler("ZYX", degrees=True), [30, 0, 0],
                       atol=1e-4)
    system.turn[LEFT] = Rotation.from_euler("X", 30, degrees=True)  # up
    assert tracker.read("left").rotation.apply([1, 0, 0])[2] == pytest.approx(0.5, abs=1e-6)


@pytest.mark.parametrize("facing", [0, 40, 90, -135, 180])
@pytest.mark.parametrize("worn", [True, False])
def test_pushing_forward_moves_the_robot_forward(facing, worn):
    system = FakeSystem(facing)
    system.worn = worn
    if not worn:  # a headset on the desk points anywhere
        system.turn[HMD] = Rotation.from_euler("Y", 77, degrees=True)
    tracker = SteamVRTracker(system=system)
    assert tracker.align() == ("headset" if worn else "hands")
    wrist = WristFollower(Pose(np.array([0.0, 0.0, 0.3])), max_speed=1e9)
    wrist.update(0.01, None, tracker.read("right"))
    x, y, z = system.local[RIGHT]
    system.local[RIGHT] = (x - 0.05, y + 0.1, z - 0.2)
    out = wrist.update(0.01, None, tracker.read("right"))
    assert np.allclose(out.position, [0.2, 0.05, 0.4], atol=1e-5)


def test_one_hand_without_headset_uses_the_room():
    system = FakeSystem()
    del system.local[HMD], system.local[LEFT]
    tracker = SteamVRTracker(system=system)
    assert tracker.read("left") is None
    assert tracker.align() == "room"
    system.result[RIGHT] = openvr.TrackingResult_Running_OutOfRange
    assert tracker.read("right") is None
    assert tracker.align() is None


def test_serial_picks_a_tracker_without_a_role():
    system = FakeSystem()
    tracker = SteamVRTracker(left="LHR-5", system=system)
    assert np.allclose(tracker.read("left").position, [-3.0, -1.0, 0.0], atol=1e-6)
    assert SteamVRTracker(left="LHR-9", system=system).read("left") is None
    listed = {d["serial"]: d for d in tracker.devices()}
    assert listed["LHR-1"]["hand"] == "left" and listed["LHR-5"]["kind"] == "tracker"
    assert listed["LHR-0"]["model"] == ""


def test_steamvr_closing_is_not_an_error():
    system = FakeSystem()
    tracker = SteamVRTracker(system=system)
    assert tracker.read("left") is not None
    system.events = [openvr.VREvent_Quit]
    assert tracker.read("left") is None
    assert system.acknowledged
    assert tracker.align() is None and tracker.devices() == []
    tracker.close()
