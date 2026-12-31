"""SuperDex: load a robot hand into your scene and drive it."""

from __future__ import annotations

import re
import tempfile
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import superdex.physics as sdp
import superdex.robotics as sdr
import trimesh
from py_airglove_sdk.paths import mesh_urdf
from py_airglove_sdk.retarget import HandRetargeter as _PyRetargeter
from scipy.spatial.transform import Rotation
from superdex.physics.paths import resolve_asset

from ..types import FINGERS, Pose, check_side


@dataclass(frozen=True)
class HandModel:
    """How a SuperDex hand lines up with the retargeting model of the same hand."""

    config: str
    bot: str | None  # in SuperDex's assets; None: SuperDex has no such hand, load the URDF
    joint: Callable[[str], str]
    finger_tokens: tuple[str, str, str, str, str]
    # First links of the index, middle and little finger. They give the direction of the hand.
    knuckles: tuple[str, str, str]


_NAMED = ("_thumb_", "_index_", "_middle_", "_ring_", "_pinky_")

# Only hands whose links match the retargeting URDF at every joint angle (tests/test_superdex.py).
MODELS = {
    "dg5f": HandModel(
        config="dex:dg5f",
        bot="bots/hands/dg5f_long/{side}/dg5f_long_{side}.superdex_bot",
        joint=lambda name: "dg5f_joint_" + name.split("_dg_")[1],
        finger_tokens=("_link_1_", "_link_2_", "_link_3_", "_link_4_", "_link_5_"),
        knuckles=("dg5f_link_2_2", "dg5f_link_3_2", "dg5f_link_5_3"),
    ),
    "sharpa_wave": HandModel(
        config="dex:sharpa_wave",
        bot="bots/hands/sharpa_wave_01/{side}/sharpa_wave_01_{side}.superdex_bot",
        joint=lambda name: name,
        finger_tokens=_NAMED,
        knuckles=("{side}_index_PP", "{side}_middle_PP", "{side}_pinky_PP"),
    ),
    "wuji_hand2": HandModel(
        config="dex:wuji_hand2",
        bot="bots/hands/wuji_hand2_2/{side}/wuji_hand2_2_{side}.superdex_bot",
        joint=lambda name: name[2:],
        finger_tokens=_NAMED,
        knuckles=("index_finger_proximal", "middle_finger_proximal", "pinky_proximal"),
    ),
    "allegro_v6": HandModel(
        config="dex:allegro_v6",
        bot=None,
        joint=lambda name: name,
        finger_tokens=tuple(f"_Finger0{i}_" for i in range(1, 6)),
        knuckles=("Finger02_Link01", "Finger03_Link01", "Finger05_Link01"),
    ),
}


HULL_EDGE = 0.015  # [m]; at 0.008 a hand takes 6 s to load instead of 2


def _plain(name: str) -> str:
    """Drop the numbering some bots put in front: joint_04_thumb_mcp -> thumb_mcp."""
    return re.sub(r"^(joint|link)_\d+_", "", name)


def _load_urdf(path: str, folder: str):
    """Load a hand from the URDF it is retargeted with. ``folder`` must outlive the bot's creation.

    Its collision meshes are raw CAD: open and up to 130,000 triangles. Each link collides as its
    convex hull instead, and is still drawn with the original mesh.
    """
    prefab = sdr.load_bot_prefab_from_urdf_file(path)
    for link in prefab.links:
        if not link.shape_file:
            continue
        points = trimesh.load(link.shape_file, force="mesh").vertices
        # A 1 mm grid drops the tiny facets of rounded edges.
        hull = trimesh.convex.convex_hull(np.unique(np.round(points, 3), axis=0))
        # Contacts are sampled on the triangles, so large flat faces need splitting.
        hull = hull.subdivide_to_size(HULL_EDGE)
        link.shape_file = str(Path(folder) / f"{link.name}.stl")
        hull.export(link.shape_file)
    return prefab


def _finger_of(link: str, tokens: tuple[str, ...]) -> int | None:
    """Return the finger a link belongs to. The first word counts: index_finger_middle is index."""
    name = f"_{link}_"
    found = [(name.index(token), i) for i, token in enumerate(tokens) if token in name]
    return min(found)[1] if found else None


def _pose(transform) -> Pose:
    return Pose(np.array(transform.translation, dtype=float),
                Rotation.from_quat(np.array(transform.rotation, dtype=float)))


def _transform(position, rotation: Rotation):
    return sdp.TransformRT(sdp.Quaternion(*rotation.as_quat().tolist()),
                           np.asarray(position, dtype=float))


@dataclass
class DriveGains:
    """Spring-dampers that pull the hand to its target. They are limited, so contacts push back."""

    wrist_stiffness: float = 2000.0  # [N/m]
    wrist_force: float = 60.0  # [N]
    wrist_turn_stiffness: float = 60.0  # [Nm/rad]
    wrist_torque: float = 10.0  # [Nm]
    joint_stiffness: float = 4.0  # [Nm/rad]
    joint_damping: float = 0.12  # [Nms/rad]
    joint_torque: float = 1.0  # [Nm]


class SuperDexHand:
    """An :class:`~airglovephysics_sdk.EngineHand` in a SuperDex scene.

    ``joint_names`` are the retargeting model's, so the output of
    ``HandRetargeter(MODELS[model].config, side)`` goes straight in. ``assets`` is the ``assets``
    folder of a SuperDex checkout; None uses SuperDex's own search (``SUPERDEX_ASSETS_PATH``).
    """

    def __init__(self, scene, context, model: str, side: str, wrist: Pose | None = None,
                 assets: str | Path | None = None, gains: DriveGains | None = None):
        if model not in MODELS:
            raise ValueError(f"unknown hand {model!r}, choose from {sorted(MODELS)}")
        self.model = MODELS[model]
        self.side = check_side(side)
        self.scene = scene
        wrist = wrist or Pose()
        retargeter = _PyRetargeter(self.model.config, side=side)
        hulls = None
        if self.model.bot is None:
            path = Path(mesh_urdf(retargeter.engine.urdf_path))  # with meshes, downloaded once
            hulls = tempfile.TemporaryDirectory()
            prefab = _load_urdf(str(path), hulls.name)
        else:
            path = self.model.bot.format(side=side)
            path = resolve_asset(path) if assets is None else Path(assets).resolve() / path
            if not path.is_file():
                raise FileNotFoundError(path)
            prefab = sdr.load_bot_prefab_from_file(str(path))
        if prefab.joints[0].type != sdp.ArticulatedJointType.FREE:
            raise ValueError(f"{path.name}: the root joint is not free")
        for link in prefab.links:
            link.has_gravity = False
        links = [_plain(link.name) for link in prefab.links]
        joints = [_plain(joint.name) for joint in prefab.joints
                  if joint.type == sdp.ArticulatedJointType.REVOLUTE]

        self.bot = sdr.create_bot(scene, prefab, context)
        if hulls is not None:
            hulls.cleanup()
        self.actor = self.bot.get_articulated_actor()
        self._link_actors = [scene.get_actor(h) for h in self.actor.get_nested_link_actors()]
        dofs = self.actor.get_num_dofs()
        if dofs != 6 + len(joints):
            raise ValueError(f"{path.name}: expected {6 + len(joints)} DoFs, got {dofs}")
        limits = sdp.DynamicArrayReal2(dofs)
        self.actor.get_articulated_dof_limits(limits)
        self._limits = np.array([list(limits[i]) for i in range(6, dofs)], dtype=float)

        self._joints = self._name_joints(retargeter.joint_names, joints)
        self.joint_names = list(self._joints)
        self._fingers = [[] for _ in FINGERS]
        for link, actor in zip(prefab.links, self._link_actors, strict=True):
            finger = _finger_of(link.name, self.model.finger_tokens)
            if finger is not None and actor.is_query_supported(sdp.QueryType.TOTAL_CONTACT_FORCE):
                self._fingers[finger].append(actor)
        if not all(self._fingers):
            raise ValueError(f"{path.name}: a finger has no link that can touch anything")

        self._pose = np.zeros(dofs)
        self._pose[6:] = np.clip(0.0, self._limits[:, 0], self._limits[:, 1])
        self.actor.set_articulated_pose_from_joints(self._pose)
        self._link_from_hand = self._hand_axes(links)
        self._place(wrist)

        self._controller = self.bot.create_controller("MOCHI_ARTICULATED_POSE")
        self._controller.set_params(self._drive_params(gains or DriveGains(), prefab.joints))
        self._controller.initialize(True)
        self._observation = sdr.ControllerMochiArticulatedPoseObsv()
        self._target = sdr.ControllerMochiArticulatedPoseTarget()
        self._queries = [(actor, actor.register_query(sdp.QueryType.TOTAL_CONTACT_FORCE))
                         for finger in self._fingers for actor in finger]
        self.set_target({}, wrist)

    def _name_joints(self, names: list[str], joints: list[str]) -> dict[str, int]:
        wanted = [self.model.joint(name) for name in names]
        if sorted(wanted) != sorted(joints):
            raise ValueError(f"joints do not match: {sorted(set(wanted) ^ set(joints))}")
        return {name: joints.index(want) for name, want in zip(names, wanted, strict=True)}

    def _hand_axes(self, links: list[str]) -> Rotation:
        """Return the hand axes (X fingers, Y left, Z back of the hand) in the root link's axes."""
        root = _pose(self._link_actors[0].get_root_transform())
        index, middle, little = (
            _pose(self._link_actors[links.index(name.format(side=self.side))]
                  .get_root_transform()).position
            for name in self.model.knuckles
        )
        across = index - little if self.side == "right" else little - index
        forward = middle - root.position
        up = np.cross(forward, across)
        up /= np.linalg.norm(up)
        forward /= np.linalg.norm(forward)
        axes = np.column_stack([forward, np.cross(up, forward), up])
        return root.rotation.inv() * Rotation.from_matrix(axes)

    def _place(self, wrist: Pose) -> None:
        """Put the resting hand at ``wrist`` without simulating the way there."""
        now = _pose(self._link_actors[0].get_root_transform())
        base = _pose(self.actor.get_root_transform())
        rotation = wrist.rotation * self._link_from_hand.inv() * now.rotation.inv()
        position = wrist.position + rotation.apply(base.position - now.position)
        self.actor.set_root_transform(_transform(position, rotation * base.rotation))

    def _drive_params(self, gains: DriveGains, joints):
        def tracking(stiffness, damping, limit):
            params = sdp.PoseTrackingParams()
            params.stiffness = stiffness
            params.damping = damping
            params.saturation = limit / stiffness if stiffness > 0 else -1.0
            return params

        mass = sum(actor.get_mass() for actor in self._link_actors)
        off = tracking(0.0, 0.0, 0.0)
        root = tracking(gains.wrist_stiffness, 2.0 * np.sqrt(gains.wrist_stiffness * mass),
                        gains.wrist_force)
        # A hand is about 0.1 m from its wrist to its centre of mass.
        turn = tracking(gains.wrist_turn_stiffness,
                        2.0 * np.sqrt(gains.wrist_turn_stiffness * mass * 0.1**2),
                        gains.wrist_torque)
        joint = tracking(gains.joint_stiffness, gains.joint_damping, gains.joint_torque)
        drive = sdp.PoseControllerParams()
        drive.link_pos_tracking = [root] + [off] * (len(joints) - 1)
        drive.link_rot_tracking = [turn] + [off] * (len(joints) - 1)
        drive.joint_tracking = [
            joint if j.type == sdp.ArticulatedJointType.REVOLUTE else off for j in joints]
        params = sdr.ControllerMochiArticulatedPoseParams()
        params.pose_controller_params = drive
        return params

    def joint_positions(self) -> dict[str, float]:
        pose = sdp.DynamicArrayReal(len(self._pose))
        self.actor.get_articulated_pose(pose)
        return {name: float(pose[6 + dof]) for name, dof in self._joints.items()}

    def wrist_pose(self) -> Pose:
        root = _pose(self._link_actors[0].get_root_transform())
        return Pose(root.position, root.rotation * self._link_from_hand)

    def set_target(self, joints: Mapping[str, float], wrist: Pose) -> None:
        for name, angle in joints.items():
            dof = self._joints[name]
            self._pose[6 + dof] = np.clip(angle, *self._limits[dof])
        self._target.world_from_root = _transform(
            wrist.position, wrist.rotation * self._link_from_hand.inv())
        self._target.pose_dofs = self._pose[6:]
        self._controller.compute_output(self._observation, self._target)

    def finger_forces(self) -> np.ndarray:
        """Return the force [N] other objects put on each finger.

        Fingers of the same hand touching each other are left out: neighbours rub in many poses,
        and the glove would vibrate with nothing in the hand.
        """
        return np.array([sum(np.linalg.norm(self._outside_force(actor)) for actor in finger)
                         for finger in self._fingers])

    def _outside_force(self, actor) -> np.ndarray:
        force = np.array(actor.get_contact_force_world(), dtype=float)
        if not force.any():
            return force
        for other in self._link_actors:
            if other is not actor:
                force -= np.array(actor.get_contact_force_from_actor_world(other), dtype=float)
        # What single precision leaves of cancelled self-contact is not a touch.
        return force if np.linalg.norm(force) > 1e-3 else np.zeros(3)

    def close(self) -> None:
        """Remove the hand from the scene."""
        if self.bot is None:
            return
        for actor, query in self._queries:
            actor.cancel_query(query)
        self._controller = None
        sdr.destroy_bot(self.scene, self.bot)
        self.bot = self.actor = None
        self._link_actors = self._fingers = self._queries = []

    def __enter__(self) -> SuperDexHand:
        return self

    def __exit__(self, *_) -> None:
        self.close()
