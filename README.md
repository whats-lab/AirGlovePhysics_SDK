# AirGlovePhysics_SDK

AirGlove로 물리엔진 속 로봇 손을 움직이고, 로봇 손이 받은 접촉력을 글러브 진동으로 돌려주는 주식회사 왓츠랩(WHATs LAB Corp)의 Python SDK입니다.

```
AirGlove ── Spine ── airgloveclient_sdk ── [ 이 SDK ] ── 물리엔진의 로봇 손
         ◀─────────────── 진동 ───────────────── 접촉력 ──┘
```

| 물리엔진 | 상태 |
|---|---|
| SuperDex 1.2.0 | 지원 (Windows x64, Linux x64) |
| MuJoCo | 예정 |
| Newton | 예정 |

지원하는 SuperDex 로봇 손(양손): `dg5f`(Tesollo DG-5F), `sharpa_wave`(Sharpa Wave), `wuji_hand2`(Wuji Hand 2), `allegro_v6`(Wonik Allegro Hand V6).
리타게팅 모델과 SuperDex 모델의 모든 링크가 0.5 mm 안에서 일치하는 것만 넣었습니다. SuperDex에 없는 Allegro V6는 리타게팅용 URDF를 그대로 불러오며, 충돌 모양은 링크마다 볼록 껍질로 단순화합니다. Allegro V5는 관절 축과 영점이 달라 아직 지원하지 않습니다.

## 설치

Python 3.12 또는 3.13과 git이 필요합니다.

```bash
git clone https://github.com/whats-lab/AirGlovePhysics_SDK.git    # ZIP으로 받았다면 생략
cd AirGlovePhysics_SDK
python -m venv .venv            # Windows: .venv\Scripts\activate   Linux: source .venv/bin/activate
pip install -e ".[superdex,viewer,steamvr]"
python tools/fetch_superdex_assets.py       # 로봇 손 모델 (기본 dg5f, 전부는 all, allegro_v6는 필요 없음)
```

리타게팅용 손 모델은 처음 실행할 때 `~/.cache/py_airglove_sdk`에 자동으로 받습니다.

## 실행

```bash
python examples/superdex_hand.py --synthetic    # 글러브 없이: 저절로 쥐었다 펴는 손
python examples/superdex_hand.py                # 글러브: Spine 3.0.0 이상을 같은 PC에서 먼저 실행
python examples/superdex_hand.py --side both    # 양손 (기본은 오른손)
python examples/superdex_hand.py --hand allegro_v6    # 다른 로봇 손 (첫 실행에 모델을 받음)
```

SuperDex 뷰어는 씬을 멈춘 채로 엽니다. 뷰어의 재생 버튼을 눌러야 손이 움직입니다. 화면 없이 돌리려면 `--headless`를 붙입니다.

## 손목 위치: VIVE 트래커, Quest 컨트롤러

글러브만 쓰면 로봇 손은 제자리에서 회전만 합니다. 손을 뻗어 움직이려면 손목에 트래커나 컨트롤러를 고정하고 SteamVR로 위치를 받습니다. 다른 장비도 SteamVR에 왼손·오른손 컨트롤러로 보이면 쓸 수 있습니다.

> Quest 컨트롤러는 Windows에서 실물로 확인했습니다. VIVE 트래커와 Linux에서의 SteamVR 연결은 아직 실물로 확인하지 않았습니다.

1. SteamVR을 켜고 장비를 연결합니다.
   - **VIVE 트래커:** SteamVR 설정의 트래커 관리에서 역할을 Held in Hand(왼손/오른손)로 정합니다. 헤드셋 없이 쓰려면 SteamVR 설정을 따로 바꿔야 합니다.
   - **Quest 컨트롤러:** Steam Link 등으로 Quest를 SteamVR에 연결합니다. 컨트롤러가 카메라에 보여야 하므로 헤드셋을 쓰고 있어야 합니다.
2. 장비가 보이는지 확인합니다. `hand`에 left/right, `state`에 tracked가 나와야 합니다.

   ```bash
   python -m airglovephysics_sdk.trackers
   ```

3. 실행하고, 안내가 나오면 두 손을 어깨너비로 나란히 앞으로 뻗은 채 3초 기다립니다. 이때의 손 위치가 기준이 됩니다. 터미널에서 Enter를 누르면 다시 맞춥니다.

   ```bash
   python examples/superdex_hand.py --side both --steamvr
   ```

역할을 정할 수 없으면 2번에서 나온 serial로 직접 고릅니다: `--left-tracker LHR-XXXXXXXX --right-tracker LHR-YYYYYYYY`

정면은 쓰고 있는 헤드셋, 없으면 나란히 뻗은 두 손으로 정합니다. 헤드셋 없이 한 손만 쓰면 SteamVR 룸 설정의 정면을 따릅니다.

## 내 씬에 넣기

씬과 스텝은 사용하는 쪽이 관리합니다. 스텝 앞뒤로 두 줄만 넣으면 됩니다.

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
        teleop.before_step(1 / 200, tracker=None)   # 글러브 → 로봇 손 목표
        scene.step(1 / 200)
        teleop.after_step()                         # 접촉력 → 글러브 진동
```

- **손목 위치:** VIVE 트래커와 Quest 컨트롤러는 `airglovephysics_sdk.trackers.SteamVRTracker`의 `read(side)` 값을 `tracker`에 넘깁니다. 손을 뻗고 `align()`을 부른 뒤 `teleop.reset()`을 부르면 기준이 맞춰집니다. 모션캡처 같은 다른 장비는 직접 `Pose(position, rotation)`을 만들어 넘깁니다. 단위는 미터, 축은 사용자의 정면이 X, 왼쪽이 Y, 위가 Z입니다. 넘기지 않으면 제자리에서 회전만 합니다.
- **초기화:** 손을 정면으로 뻗고 `teleop.reset()`을 부르면 로봇 손이 시작 위치로 돌아가고 그 순간의 손이 새 기준이 됩니다.
- **클러치:** `teleop.wrist.engage(False)`로 놓고 `engage()`로 다시 잡습니다. 손목 위치는 튀지 않고 이어집니다.
- **신호 끊김:** 글러브가 0.2초 넘게 조용하면 손가락은 마지막 자세를 유지하고 진동은 꺼집니다.
- **진동 세기:** `HapticMapper(thresholds=(0.2, 1.5, 5.0))`이 힘[N]을 1·2·3단계로 바꿉니다. 기본값은 실물 글러브로 조정하지 않은 값입니다. 같은 손의 손가락끼리 닿는 힘은 뺍니다.

- **양손:** `GloveSource` 하나에 손마다 `SuperDexHand`, `HandRetargeter`, `HandTeleop`을 만듭니다. 모든 `before_step`을 부른 뒤 씬을 한 번 스텝하고, 모든 `after_step`을 부릅니다.
- **속도:** 리타게팅이 손당 약 3 ms로 가장 느려서 물리 스텝과 별개로 초당 60번 풉니다(`retarget_rate`). 양손이면 100 Hz 스텝을 권합니다.

## 다른 물리엔진 붙이기

`airglovephysics_sdk.EngineHand`의 다섯 항목(`joint_names`, `joint_positions`, `wrist_pose`, `set_target`, `finger_forces`)을 구현하면 `HandTeleop`이 그대로 동작합니다. `engines/superdex.py`가 예입니다.

## 라이선스

[주식회사 왓츠랩 소스 코드 라이선스](LICENSE)를 따릅니다. [Py_AirGlove_SDK](https://github.com/whats-lab/Py_AirGlove_SDK)와 같은 조건입니다.

- **허용:** 비영리 목적의 내부 연구·개발, 기술 평가, 내부 시제품 제작
- **금지:** 영리적 이용, 서면 승인 없는 제3자 제공, 수정본 배포

자세한 조건은 `LICENSE`가 우선합니다. 그 밖의 용도는 왓츠랩의 서면 승인이 필요합니다.

함께 쓰는 다른 저작물:

- [pyopenvr](https://github.com/cmbruns/pyopenvr)(SteamVR 연결)는 BSD 라이선스입니다.
- AirGlove 통신 라이브러리는 [AirGloveClient_SDK](https://github.com/whats-lab/AirGloveClient_SDK)의 라이선스를 따릅니다.
- SuperDex 코드는 Apache-2.0입니다. 로봇 손 모델은 제조사마다 라이선스가 다르며 이 저장소에 포함하지 않습니다. 받은 폴더의 `LICENSE`를 확인합니다.
- DG-5F: The 3D models of the Tesollo hand/gripper are provided by Tesollo, Inc. (https://tesollo.com) and are used with permission.
- SuperDex는 Meta의 프로젝트이며, 이 SDK는 Meta의 공식 제품이 아닙니다.
