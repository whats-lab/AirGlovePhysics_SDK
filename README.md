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

지원하는 SuperDex 로봇 손(양손): `dg5f`(Tesollo DG-5F), `sharpa_wave`(Sharpa Wave), `wuji_hand2`(Wuji Hand 2).
리타게팅 모델과 SuperDex 모델의 모든 링크가 0.5 mm 안에서 일치하는 것만 넣었습니다. Allegro V5는 관절 축과 영점이 달라 아직 지원하지 않습니다.

## 설치

Python 3.12 또는 3.13과 git이 필요합니다.

```bash
git clone https://github.com/whats-lab/AirGlovePhysics_SDK.git
cd AirGlovePhysics_SDK
python -m venv .venv            # Windows: .venv\Scripts\activate   Linux: source .venv/bin/activate
pip install -e ".[superdex,viewer]"
python tools/fetch_superdex_assets.py       # 로봇 손 모델 (기본 dg5f, 전부는 all)
```

리타게팅용 손 모델은 처음 실행할 때 `~/.cache/py_airglove_sdk`에 자동으로 받습니다.

## 실행

```bash
python examples/superdex_hand.py --synthetic    # 글러브 없이: 저절로 쥐었다 펴는 손
python examples/superdex_hand.py                # 글러브: Spine 3.0.0 이상을 같은 PC에서 먼저 실행
```

SuperDex 뷰어는 씬을 멈춘 채로 엽니다. 뷰어의 재생 버튼을 눌러야 손이 움직입니다. 화면 없이 돌리려면 `--headless`를 붙입니다.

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

- **손목 위치:** 글러브는 손목이 어디 있는지 모릅니다. VR 컨트롤러나 트래커의 자세를 `tracker=Pose(position, rotation)`으로 넘깁니다. 단위는 미터, 축은 사용자의 정면이 X, 왼쪽이 Y, 위가 Z입니다. 넘기지 않으면 제자리에서 회전만 합니다.
- **초기화:** 손을 정면으로 뻗고 `teleop.reset()`을 부르면 로봇 손이 시작 위치로 돌아가고 그 순간의 손이 새 기준이 됩니다.
- **클러치:** `teleop.wrist.engage(False)`로 놓고 `engage()`로 다시 잡습니다. 손목 위치는 튀지 않고 이어집니다.
- **신호 끊김:** 글러브가 0.2초 넘게 조용하면 손가락은 마지막 자세를 유지하고 진동은 꺼집니다.
- **진동 세기:** `HapticMapper(thresholds=(0.2, 1.5, 5.0))`이 힘[N]을 1·2·3단계로 바꿉니다. 기본값은 실물 글러브로 조정하지 않은 값입니다. 같은 손의 손가락끼리 닿는 힘은 뺍니다.

## 다른 물리엔진 붙이기

`airglovephysics_sdk.EngineHand`의 다섯 항목(`joint_names`, `joint_positions`, `wrist_pose`, `set_target`, `finger_forces`)을 구현하면 `HandTeleop`이 그대로 동작합니다. `engines/superdex.py`가 예입니다.

## 라이선스

이 저장소의 라이선스는 아직 정하지 않았습니다. 사내 용도로만 사용합니다.

- [Py_AirGlove_SDK](https://github.com/whats-lab/Py_AirGlove_SDK)(리타게팅)는 영리적 이용과 제3자 제공을 금지합니다.
- SuperDex 코드는 Apache-2.0입니다. 로봇 손 모델은 제조사마다 라이선스가 다르며 이 저장소에 포함하지 않습니다. 받은 폴더의 `LICENSE`를 확인합니다.
- SuperDex는 Meta의 프로젝트이며, 이 SDK는 Meta의 공식 제품이 아닙니다.
