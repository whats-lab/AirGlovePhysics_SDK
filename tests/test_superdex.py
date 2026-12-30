import os
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sdp = pytest.importorskip("superdex.physics")
sdr = pytest.importorskip("superdex.robotics")
import trimesh  # noqa: E402

from airglovephysics_sdk import HandRetargeter, HandTeleop, Pose, SyntheticSource  # noqa: E402
from airglovephysics_sdk.engines.superdex import (  # noqa: E402
    MODELS,
    SuperDexHand,
    _finger_of,
    _plain,
)

ASSETS = Path(os.environ.get("SUPERDEX_ASSETS_PATH")
              or Path(__file__).resolve().parents[1] / ".superdex" / "assets")
DT = 1.0 / 200.0
HOME = Pose(np.array([0.1, -0.2, 0.3]), Rotation.from_euler("ZYX", [40, 10, -20], degrees=True))


@pytest.fixture(scope="session")
def context():
    sdp.initialize(num_worker_threads=0)
    return sdr.create_context()


@pytest.fixture(params=[(m, s) for m in MODELS for s in ("right", "left")], ids="-".join)
def hand(request, context):
    model, side = request.param
    bot = MODELS[model].bot
    if bot is not None and not (ASSETS / bot.format(side=side)).is_file():
        message = f"run tools/fetch_superdex_assets.py {model}"
        pytest.fail(message) if os.environ.get("CI") else pytest.skip(message)
    scene = sdp.create_scene("test")
    scene.set_gravity([0.0, 0.0, -9.81])
    hand = SuperDexHand(scene, context, model, side, HOME, assets=ASSETS)
    hand.name = model
    yield hand
    hand.close()


def run(teleop, steps, tracker=None):
    peak = np.zeros(5)
    for _ in range(steps):
        teleop.before_step(DT, tracker)
        teleop.hand.scene.step(DT)
        teleop.after_step()
        peak = np.maximum(peak, teleop.hand.finger_forces())
    return peak


def teleop_of(hand, curl=0.0):
    source = SyntheticSource(curl=curl)
    retargeter = HandRetargeter(hand.model.config, hand.side)
    return source, HandTeleop(source, retargeter, hand, hand.side)


def test_links_match_the_retargeting_model(hand):
    """Same names are not enough: Allegro V5 has them too, with other joint axes and zeros."""
    engine = HandRetargeter(hand.model.config, hand.side)._retargeter.engine
    tips = [finger[-1] for finger in hand._fingers]
    rng = np.random.default_rng(0)
    robot, human = [], []
    for _ in range(20):
        low, high = engine.joint_limits.T
        q = low + rng.random(len(low)) * (high - low)
        pose = np.zeros(6 + len(q))
        for name, angle in zip(engine.joint_names, q, strict=True):
            pose[6 + hand._joints[name]] = angle
        hand.actor.set_articulated_pose_from_joints(pose)
        links = {_plain(a.get_name().split("/")[-1]): a for a in hand._link_actors}
        frames = {}
        for frame in engine.kinematics.link_names:
            for name in (frame, frame[2:], frame.replace("rl_dg_", "dg5f_link_")
                         .replace("ll_dg_", "dg5f_link_")):
                if name in links:
                    frames[frame] = np.array(links[name].get_root_transform().translation)
        assert len(frames) >= len(tips) * 4
        robot.append(list(frames.values()))
        ids = engine.kinematics.frame_ids(list(frames))
        human.append(engine.kinematics.frames(engine.full_qpos(q), ids)[0])
    a = np.reshape(human, (-1, 3))
    b = np.reshape(robot, (-1, 3))
    turn, _ = Rotation.align_vectors(b - b.mean(0), a - a.mean(0))
    error = np.linalg.norm(turn.apply(a - a.mean(0)) - (b - b.mean(0)), axis=1)
    assert error.max() < 5e-4


def test_starts_at_the_wrist_pose(hand):
    wrist = hand.wrist_pose()
    assert np.allclose(wrist.position, HOME.position, atol=1e-5)
    assert (wrist.rotation * HOME.rotation.inv()).magnitude() < 1e-3
    # The thumb is on the inner side: left of a right hand, right of a left hand.
    thumb, little = (wrist.rotation.inv().apply(
        np.array(hand._fingers[i][-1].get_root_transform().translation) - wrist.position)
        for i in (0, 4))
    assert (thumb[1] - little[1]) * (1 if hand.side == "right" else -1) > 0.03


def test_empty_hand_follows_and_stays_quiet(hand):
    source, teleop = teleop_of(hand)
    run(teleop, 100)
    tips = [np.array(f[-1].get_root_transform().translation) for f in hand._fingers]
    for curl in (0.5, 1.0, 0.0):
        source.curl = curl
        assert run(teleop, 120).max() == 0.0
        assert source.haptics[hand.side] == [0] * 5
        for name, angle in hand.joint_positions().items():
            goal = np.clip(teleop.joint_target[name], *hand._limits[hand._joints[name]])
            # The open ring and little finger of an Allegro V6 lean on each other.
            assert abs(angle - goal) < np.radians(5 if hand.name == "allegro_v6" else 3)
        if curl == 1.0:
            down = HOME.rotation.apply([0, 0, -1])
            for finger, tip in zip(hand._fingers[1:], tips[1:], strict=True):
                now = np.array(finger[-1].get_root_transform().translation)
                assert np.dot(now - tip, down) > 0.01


def test_ball_is_felt_and_let_go(hand):
    wrist = hand.wrist_pose()
    knuckles = np.mean([np.array(f[0].get_root_transform().translation)
                        for f in hand._fingers[1:4]], axis=0)
    mesh = trimesh.creation.icosphere(subdivisions=3, radius=0.03)
    shape = sdp.create_tri_mesh_shape(np.asarray(mesh.vertices, np.float32).ravel(),
                                      np.asarray(mesh.faces, np.int32).ravel())
    position = knuckles + wrist.rotation.apply([0.035, 0.0, -0.055])
    ball = hand.scene.create_rigid_actor(
        name="ball", shape=shape, mass=0.05, has_gravity=False,
        world_from_local=sdp.TransformRT([0.0, 0.0, 0.0, 1.0], position))
    # A soft spring keeps it within reach; a free ball is pushed out of some hands.
    hand.scene.create_rigid_pivot_position_constraint(
        actor=ball.get_handle(), target_position=position, stiffness=40.0, damping=2.0)
    source, teleop = teleop_of(hand)
    run(teleop, 60)
    assert source.haptics[hand.side] == [0] * 5
    source.curl = 0.8
    assert run(teleop, 200).max() > 1.0
    assert max(source.haptics[hand.side]) > 0
    source.curl = 0.0
    run(teleop, 200)
    assert source.haptics[hand.side] == [0] * 5


def test_wrist_follows_the_tracker(hand):
    _, teleop = teleop_of(hand)
    run(teleop, 20, Pose())
    run(teleop, 200, Pose(np.array([0.1, 0.05, -0.02])))
    want = HOME.position + HOME.rotation.apply([0.1, 0.05, -0.02])
    assert np.allclose(hand.wrist_pose().position, want, atol=2e-3)


def test_finger_names():
    tokens = MODELS["wuji_hand2"].finger_tokens
    assert _finger_of("link_13_index_finger_middle", tokens) == 1
    assert _finger_of("link_04_thumb_middle", tokens) == 0
    assert _finger_of("link_58_wrist_imu_frame", tokens) is None
