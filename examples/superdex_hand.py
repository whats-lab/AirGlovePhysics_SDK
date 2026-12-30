#!/usr/bin/env python3
"""Move a SuperDex robot hand with the AirGlove and feel the ball it touches.

    python tools/fetch_superdex_assets.py
    python examples/superdex_hand.py                # AirGlove through Spine, with the viewer
    python examples/superdex_hand.py --side both    # both hands
    python examples/superdex_hand.py --synthetic    # no glove: a hand that opens and closes
"""

import argparse
import time
from pathlib import Path

import numpy as np
import superdex.physics as sdp
import superdex.robotics as sdr
import trimesh

from airglovephysics_sdk import GloveSource, HandRetargeter, HandTeleop, Pose, SyntheticSource
from airglovephysics_sdk.engines.superdex import MODELS, SuperDexHand

ASSETS = Path(__file__).resolve().parents[1] / ".superdex" / "assets"
DT = 1.0 / 100.0
BALL_RADIUS = 0.03
HAND_GAP = 0.4


def add_ball(scene, hand):
    """Float a ball in front of the palm, where the closing fingers meet it, on a soft spring."""
    mesh = trimesh.creation.icosphere(subdivisions=3, radius=BALL_RADIUS)
    shape = sdp.create_tri_mesh_shape(np.asarray(mesh.vertices, np.float32).ravel(),
                                      np.asarray(mesh.faces, np.int32).ravel())
    wrist = hand.wrist_pose()
    position = wrist.position + wrist.rotation.apply([0.15, 0.0, -0.05])
    ball = scene.create_rigid_actor(
        name=f"ball_{hand.side}", shape=shape, mass=0.05, has_gravity=False,
        world_from_local=sdp.TransformRT([0.0, 0.0, 0.0, 1.0], position))
    scene.create_rigid_pivot_position_constraint(
        actor=ball.get_handle(), target_position=position, stiffness=40.0, damping=2.0)
    return ball


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--hand", default="dg5f", choices=sorted(MODELS))
    parser.add_argument("--side", default="right", choices=["left", "right", "both"])
    parser.add_argument("--synthetic", action="store_true", help="run without a glove")
    parser.add_argument("--headless", action="store_true", help="no viewer")
    parser.add_argument("--seconds", type=float, help="stop after this much simulated time")
    parser.add_argument("--port", type=int, default=4040, help="port Spine sends to")
    parser.add_argument("--spine-port", type=int, default=4042, help="port Spine listens on")
    parser.add_argument("--pair", type=int, default=1)
    args = parser.parse_args()

    sdp.initialize(num_worker_threads=0)
    context = sdr.create_context()
    scene = sdp.create_scene("AirGlove hand")
    scene.set_gravity([0.0, 0.0, -9.81])
    sides = ["left", "right"] if args.side == "both" else [args.side]
    hands = []
    for side in sides:
        across = 0.0 if len(sides) == 1 else HAND_GAP / 2 * (1 if side == "left" else -1)
        hand = SuperDexHand(scene, context, args.hand, side, Pose(np.array([0.0, across, 0.3])),
                            assets=ASSETS if ASSETS.is_dir() else None)
        add_ball(scene, hand)
        hands.append(hand)

    if args.synthetic:
        source = SyntheticSource(clock=scene.get_total_simulation_time)
    else:
        source = GloveSource(listen_port=args.port, spine_port=args.spine_port, pair=args.pair)
        print(f"Waiting for Spine on UDP {args.port}. Hold your hand forward, palm down.")

    viewer = None
    if not args.headless:
        from superdex.physics import debugger as viewer

        sdp.get_debug_server().set_coordinate_space(
            sdp.CoordinateSpace(axes=sdp.CoordinateSpaceAxes.FLU))
        if not viewer.attach():
            raise SystemExit("No viewer. Install the [viewer] extra or use --headless.")

    teleops = [HandTeleop(source, HandRetargeter(MODELS[args.hand].config, hand.side), hand,
                          hand.side) for hand in hands]
    if viewer is not None:
        print("If the viewer opened paused, press play in it.", flush=True)
    next_step, steps, shown = time.perf_counter(), 0, None
    try:
        while args.seconds is None or steps * DT < args.seconds:
            if viewer is not None and not viewer.is_attached():
                break
            for teleop in teleops:
                teleop.before_step(DT)
            scene.step(DT)
            for teleop in teleops:
                teleop.after_step()
            steps += 1
            state = [(t.side, "tracked" if t.tracked else "no glove", t.levels) for t in teleops]
            if state != shown:
                shown = state
                print(f"{steps * DT:7.2f} s  haptics thumb..little  "
                      + "  ".join(f"{side} {status} {levels}" for side, status, levels in state),
                      flush=True)
            # Keep real time, but do not fast-forward after a pause in the viewer.
            next_step = max(next_step + DT, time.perf_counter() - 0.05)
            time.sleep(max(0.0, next_step - time.perf_counter()))
    except KeyboardInterrupt:
        pass
    finally:
        for teleop in teleops:
            teleop.close()
        source.close()
        for hand in hands:
            hand.close()
        print(f"{steps * DT:.1f} s simulated")


if __name__ == "__main__":
    main()
