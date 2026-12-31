# AirGlovePhysics_SDK

AirGlove로 물리엔진의 로봇 손을 조종하고 접촉력을 진동으로 돌려주는 Python SDK. 지금은 SuperDex만 지원하고 MuJoCo, Newton을 추가할 예정이다.

## 빌드·테스트·실행

```bash
pip install -e ".[superdex,viewer,dev]"
python tools/fetch_superdex_assets.py all
ruff check .
pytest
python examples/superdex_hand.py --synthetic --headless --seconds 5
```

로봇 손 모델이 없으면 `tests/test_superdex.py`는 건너뛴다(CI에서는 실패한다).

## 디렉터리 구조

- `src/airglovephysics_sdk/`: 엔진과 무관한 부분. 입력(`sources`), 리타게팅(`retarget`), 손목(`wrist`), SteamVR 트래커(`trackers`), 진동(`haptics`), 연결(`teleop`), 엔진이 구현할 인터페이스(`engine`)
- `src/airglovephysics_sdk/engines/`: 엔진별 구현. 엔진 패키지는 여기서만 import한다
- `tools/`: SuperDex 로봇 손 모델 받기
- `examples/`, `tests/`

## 하지 말 것

- main에 직접 push하지 않는다. 모든 변경은 PR로 올린다.
- Spine의 OSC 메시지를 직접 해석하지 않는다. `airgloveclient_sdk`를 쓴다.
- 로봇 손을 관절 이름만 보고 `MODELS`에 추가하지 않는다. `test_links_match_the_retargeting_model`을 통과해야 한다. SuperDex에 없는 손은 `bot=None`으로 두면 리타게팅용 URDF를 불러온다.
- 로봇 손 모델(`.superdex/`)을 커밋하지 않는다. 제조사 라이선스가 따로 있다.
- 좌표계는 오른손, 미터, X 앞 · Y 왼쪽 · Z 위로 통일한다. 글러브 회전 변환은 `glove_rotation_to_world` 한 곳에만 둔다.
