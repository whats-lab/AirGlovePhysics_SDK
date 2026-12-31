# AirGlovePhysics_SDK

A Python SDK by WHATs LAB Corp that drives robot hands in physics engines with the AirGlove, and plays the contact forces on the robot hand back as glove vibration.

```
AirGlove ── Spine ── airgloveclient_sdk ── [ this SDK ] ── robot hand in the physics engine
         ◀────────────── vibration ───────────── contact force ──┘
```

| Physics engine | Status |
|---|---|
| SuperDex 1.2.0 | Supported (Windows x64, Linux x64) |
| MuJoCo | Planned |
| Newton | Planned |

Supported robot hands in SuperDex, left and right: `dg5f` (Tesollo DG-5F), `sharpa_wave` (Sharpa Wave), `wuji_hand2` (Wuji Hand 2), `allegro_v6` (Wonik Allegro Hand V6).

A hand is supported only when every link of its SuperDex model matches the retargeting model within 0.5 mm. SuperDex has no Allegro V6, so it is loaded from the retargeting URDF, and each link collides as its convex hull. Allegro V5 is not supported yet because its joint axes and zero positions differ between the two models.

## Installation

You need Python 3.12 or 3.13, and git.

```bash
git clone https://github.com/whats-lab/AirGlovePhysics_SDK.git
cd AirGlovePhysics_SDK
python -m venv .venv
.venv\Scripts\activate             # Windows
source .venv/bin/activate          # Linux
pip install -e ".[superdex,viewer,steamvr]"
python tools/fetch_superdex_assets.py       # robot hand models: dg5f by default, "all" for every hand
```

`allegro_v6` does not need the last step. The retargeting hand models are downloaded to `~/.cache` on first use.

## Running the example

```bash
python examples/superdex_hand.py --synthetic          # no glove: a hand that opens and closes
python examples/superdex_hand.py                      # AirGlove: start Spine 3.0.0 or later on the same PC first
python examples/superdex_hand.py --side both          # both hands (default: right)
python examples/superdex_hand.py --hand allegro_v6    # another robot hand
```

The SuperDex viewer opens paused. Press its play button to start. Add `--headless` to run without a viewer.

## Wrist position: VIVE Trackers and Quest controllers

With the glove alone, the robot hand turns but stays in place. To move it, fix a tracker or a controller to your wrist and get its position through SteamVR. Other devices work too if SteamVR shows them as a left or right hand controller.

> Quest controllers were tested with real hardware on Windows. VIVE Trackers, and SteamVR on Linux, have not been tested with real hardware yet.

1. Start SteamVR and connect your devices.
   - **VIVE Tracker:** in the tracker management page of the SteamVR settings, set the role to Held in Hand (left or right). Using trackers without a headset needs extra SteamVR configuration.
   - **Quest controller:** connect the Quest to SteamVR, for example with Steam Link. Wear the headset, because its cameras have to see the controllers.
2. Check that the devices are found. `hand` should say left or right, and `state` should say tracked.

   ```bash
   python -m airglovephysics_sdk.trackers
   ```

3. Run the example. When it asks you to, hold both hands forward, side by side and shoulder-width apart, for 3 seconds. This becomes the reference position. Press Enter in the terminal to set it again.

   ```bash
   python examples/superdex_hand.py --side both --steamvr
   ```

If you cannot set a role, choose the devices by the serial numbers from step 2: `--left-tracker LHR-XXXXXXXX --right-tracker LHR-YYYYYYYY`

The forward direction comes from the headset while you wear it, otherwise from your two hands held side by side. With one hand and no headset, it is the forward direction of the SteamVR room setup.

## Using it in your own scene

You own the scene and step it. Add one call before each step and one after it.

```python
import numpy as np
import superdex.physics as sdp
import superdex.robotics as sdr
from airglovephysics_sdk import GloveSource, HandRetargeter, HandTeleop, Pose
from airglovephysics_sdk.engines.superdex import MODELS, SuperDexHand

sdp.initialize(num_worker_threads=0)
context = sdr.create_context()
scene = sdp.create_scene("my scene")

hand = SuperDexHand(scene, context, "dg5f", "right", Pose(np.array([0.0, 0.0, 0.3])),
                    assets=".superdex/assets")
retargeter = HandRetargeter(MODELS["dg5f"].config, "right")

with GloveSource() as glove, HandTeleop(glove, retargeter, hand, "right") as teleop:
    while True:
        teleop.before_step(1 / 200, tracker=None)   # glove -> robot hand target
        scene.step(1 / 200)
        teleop.after_step()                         # contact force -> glove vibration
```

- **Wrist position:** for VIVE Trackers and Quest controllers, pass the result of `read(side)` from `airglovephysics_sdk.trackers.SteamVRTracker` as `tracker`. To set the reference, hold your hands forward, call `align()`, then `teleop.reset()`. For other devices such as motion capture, pass your own `Pose(position, rotation)`, in metres, with X pointing where the user faces, Y left and Z up. With None the hand only turns in place.
- **Reset:** hold your hand forward and call `teleop.reset()`. The robot hand returns to its start position, and your hand at that moment becomes the new reference.
- **Clutch:** `teleop.wrist.engage(False)` lets go of the robot wrist and `engage()` takes it again. The position continues without a jump.
- **Signal loss:** when the glove is silent for more than 0.2 s, the fingers hold their last pose and the vibration stops.
- **Vibration strength:** `HapticMapper(thresholds=(0.2, 1.5, 5.0))` turns force [N] into levels 1, 2 and 3. The defaults are starting values, so adjust them to your scene. Forces between fingers of the same hand are left out.
- **Both hands:** use one `GloveSource`, and one `SuperDexHand`, `HandRetargeter` and `HandTeleop` per hand. Call every `before_step`, step the scene once, then call every `after_step`.
- **Speed:** retargeting is the slowest part at about 3 ms per hand, so it runs 60 times per second (`retarget_rate`), independent of the physics step. For both hands we recommend stepping at 100 Hz.

## Adding another physics engine

Implement the five members of `airglovephysics_sdk.EngineHand` (`joint_names`, `joint_positions`, `wrist_pose`, `set_target`, `finger_forces`) and `HandTeleop` works with it unchanged. See `engines/superdex.py` for an example.

## License

Licensed under the [WHATs LAB Corp Source Code License](LICENSE), the same terms as [Py_AirGlove_SDK](https://github.com/whats-lab/Py_AirGlove_SDK).

- **Allowed:** non-commercial internal research and development, technical evaluation and internal prototyping
- **Not allowed:** commercial use, sharing with third parties without written consent, distributing modified versions

This is only a summary; the `LICENSE` file prevails. Any other use needs written consent from WHATs LAB.

Other works used with this SDK:

- The AirGlove communication library is under the license of [AirGloveClient_SDK](https://github.com/whats-lab/AirGloveClient_SDK).
- [pyopenvr](https://github.com/cmbruns/pyopenvr) (SteamVR connection) is under the BSD license.
- The SuperDex code is under Apache-2.0. The robot hand models have their makers' own licenses and are not included in this repository. See the `LICENSE` file in each downloaded folder.
- DG-5F: The 3D models of the Tesollo hand/gripper are provided by Tesollo, Inc. (https://tesollo.com) and are used with permission.
- SuperDex is a project of Meta. This SDK is not an official Meta product.
