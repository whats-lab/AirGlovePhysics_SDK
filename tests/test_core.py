import numpy as np
import pytest
from airgloveclient_sdk import HandFrame, Side, WristFrame
from scipy.spatial.transform import Rotation

from airglovephysics_sdk import (
    EngineHand,
    GloveSource,
    HandSample,
    HandTeleop,
    HapticMapper,
    Pose,
    SyntheticSource,
    WristFollower,
)
from airglovephysics_sdk.sources import glove_rotation_to_world, synthetic_joints
from airglovephysics_sdk.wrist import heading

DT = 0.01


def turn(z=0.0, y=0.0, x=0.0):
    return Rotation.from_euler("ZYX", [z, y, x], degrees=True)


def apart(a, b):
    return np.degrees((a * b.inv()).magnitude())


class FakeHand:
    joint_names = ["a", "b"]

    def __init__(self):
        self.forces = np.zeros(5)
        self.joints = {"a": 0.0, "b": 0.0}
        self.wrist = Pose()

    def joint_positions(self):
        return dict(self.joints)

    def wrist_pose(self):
        return self.wrist

    def set_target(self, joints, wrist):
        self.joints, self.wrist = dict(joints), wrist

    def finger_forces(self):
        return self.forces


class FakeRetargeter:
    joint_names = ["a", "b"]

    def compute(self, sample):
        return None if sample is None else {"a": 1.0, "b": -1.0}


class FakeSource:
    def __init__(self):
        self.age = 0.0
        self.sent = []

    def read(self, side):
        return HandSample(synthetic_joints(side, 0.0), np.ones(26, bool), self.age,
                          Rotation.identity())

    def send_haptics(self, side, levels):
        self.sent.append((side, levels))


def test_haptic_levels_and_hysteresis():
    mapper = HapticMapper((1.0, 2.0, 3.0), release=0.5)
    assert mapper.update([0.0, 0.9, 1.0, 2.5, 9.0]) == [0, 0, 1, 2, 3]
    assert mapper.update([0.0, 0.9, 0.6, 1.1, 1.6]) == [0, 0, 1, 2, 3]
    assert mapper.update([0.0, 0.0, 0.4, 0.9, 1.4]) == [0, 0, 0, 1, 2]
    assert mapper.update([np.nan] * 5) == [0] * 5
    with pytest.raises(ValueError):
        HapticMapper((1.0, 1.0, 2.0))


def test_glove_rotation_axes():
    # Spine: X fingers, Y right, Z back of the hand. A positive turn about its Z goes to the right.
    half = np.sin(np.pi / 4)
    right = glove_rotation_to_world([0.0, 0.0, half, half])
    assert np.allclose(right.apply([1, 0, 0]), [0, -1, 0], atol=1e-9)
    # About its Y the fingers of a left-handed frame go down for a positive turn.
    pitched = glove_rotation_to_world([0.0, half, 0.0, half])
    assert np.allclose(pitched.apply([1, 0, 0]), [0, 0, -1], atol=1e-9)


def test_heading_of_steep_hands():
    for pitch in (0, 50, 89, 91, -89, -91):
        assert abs(heading(turn(z=30, y=pitch)) - np.radians(30)) < 1e-6


def test_wrist_keeps_tilt_and_drops_heading():
    pose, drift = turn(y=20, x=35), turn(z=137)
    wrist = WristFollower(max_turn=1e9)
    start = drift * pose
    out = wrist.update(DT, start)
    assert abs(heading(out.rotation)) < 1e-6
    level = Rotation.from_rotvec([0, 0, -heading(start)]) * start
    assert apart(out.rotation, level) < 1e-6
    # A 40 degree turn of the hand is a 40 degree turn of the robot.
    later = wrist.update(DT, turn(z=40) * start)
    assert apart(later.rotation, turn(z=40) * level) < 1e-6


def test_wrist_follows_tracker_and_clutch():
    home = Pose(np.array([0.0, 0.0, 1.0]), turn(z=90))
    wrist = WristFollower(home, max_speed=1e9, max_turn=1e9)
    at = lambda *p: Pose(np.array(p, dtype=float), turn(z=10, x=50))  # noqa: E731
    assert np.allclose(wrist.update(DT, None, at(5, 5, 5)).position, home.position)
    # Forward for the wearer is forward for the robot, which faces +Y here.
    assert np.allclose(wrist.update(DT, None, at(5.1, 5, 5)).position, [0, 0.1, 1])
    wrist.engage(False)
    assert np.allclose(wrist.update(DT, None, at(9, 9, 9)).position, [0, 0.1, 1])
    wrist.engage()
    assert np.allclose(wrist.update(DT, None, at(9, 9, 9)).position, [0, 0.1, 1])
    assert np.allclose(wrist.update(DT, None, at(9, 9, 9.2)).position, [0, 0.1, 1.2])
    # Losing the tracker holds the robot; coming back elsewhere does not make it jump.
    assert np.allclose(wrist.update(DT, None, None).position, [0, 0.1, 1.2])
    assert np.allclose(wrist.update(DT, None, at(-3, 0, 0)).position, [0, 0.1, 1.2])
    wrist.reset()
    out = wrist.update(DT, None, at(-3, 0, 0))
    assert np.allclose(out.position, home.position) and apart(out.rotation, home.rotation) < 1e-6


def test_wrist_speed_is_limited():
    wrist = WristFollower(max_speed=1.0, max_turn=np.radians(90))
    wrist.update(DT, turn(), Pose())
    out = wrist.update(DT, turn(z=80), Pose(np.array([1.0, 0, 0])))
    assert np.isclose(np.linalg.norm(out.position), 0.01)
    assert np.isclose(np.degrees(out.rotation.magnitude()), 0.9)


def test_teleop_limits_speed_and_stops_haptics_when_the_glove_is_quiet():
    hand, source = FakeHand(), FakeSource()
    assert isinstance(hand, EngineHand)
    teleop = HandTeleop(source, FakeRetargeter(), hand, "right", max_joint_speed=10.0)
    teleop.before_step(DT)
    assert hand.joints == pytest.approx({"a": 0.1, "b": -0.1})
    hand.forces = np.array([0, 9.0, 0, 0, 0])
    teleop.after_step()
    assert source.sent[-1] == ("right", [0, 3, 0, 0, 0])

    source.age = 1.0
    teleop.before_step(DT)
    teleop.after_step()
    assert not teleop.tracked
    assert hand.joints == pytest.approx({"a": 0.1, "b": -0.1})
    assert source.sent[-1] == ("right", [0] * 5)
    count = len(source.sent)
    teleop.close()
    assert len(source.sent) == count + 1 and source.sent[-1][1] == [0] * 5


def test_retargeting_has_its_own_rate():
    class Counting(FakeRetargeter):
        calls = 0

        def compute(self, sample):
            self.calls += sample is not None
            return super().compute(sample)

    for dt in (0.001, 0.005, 0.01, 1 / 60, 0.05):
        retargeter, hand = Counting(), FakeHand()
        teleop = HandTeleop(FakeSource(), retargeter, hand, "right", max_joint_speed=2.0)
        steps = round(1.0 / dt)
        for _ in range(steps):
            teleop.before_step(dt)
        assert abs(retargeter.calls - min(60, steps)) <= 1
        # The robot keeps moving in the steps between.
        assert hand.joints == pytest.approx({"a": 1.0, "b": -1.0})


def test_teleop_rejects_a_different_robot():
    hand = FakeHand()
    hand.joint_names = ["a"]
    with pytest.raises(ValueError, match="b"):
        HandTeleop(FakeSource(), FakeRetargeter(), hand, "right")


def test_glove_source_reads_the_client():
    class Client:
        wrist_age = 0.0
        sent = None

        def hand(self, side):
            assert side is Side.LEFT
            j = synthetic_joints("left", 0.5)
            return HandFrame(j[:, :4], j[:, 4:7], j[:, 7], np.ones(26, bool), 1, 2, 0.01)

        def wrist(self, side):
            return WristFrame(np.array([0, 0, 0, 1.0]), 1, 2, self.wrist_age)

        def set_haptics(self, side, levels):
            self.sent = (side, levels)

    client = Client()
    source = GloveSource(client)
    sample = source.read("left")
    assert np.allclose(sample.joints, synthetic_joints("left", 0.5))
    assert apart(sample.wrist_rotation, Rotation.identity()) < 1e-6
    client.wrist_age = 1.0
    assert source.read("left").wrist_rotation is None
    source.send_haptics("left", [0, 1, 2, 3, 0])
    assert client.sent == (Side.LEFT, [0, 1, 2, 3, 0])


def test_synthetic_hands_mirror_each_other():
    right, left = synthetic_joints("right", 0.7), synthetic_joints("left", 0.7)
    assert np.allclose(right[:, 4:7] * [-1, 1, 1], left[:, 4:7])
    mirror = np.diag([-1.0, 1.0, 1.0])
    for r, le in zip(right[:, :4], left[:, :4], strict=True):
        want = mirror @ Rotation.from_quat(r).as_matrix() @ mirror
        assert np.allclose(want, Rotation.from_quat(le).as_matrix())
    assert SyntheticSource(curl=0.0).read("right").joints[10, 6] < -0.17
