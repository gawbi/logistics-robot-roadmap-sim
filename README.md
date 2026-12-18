# 물류 피킹 로봇 로드맵 · Isaac Sim 컨셉 영상 (Phase 1–4)

물류 피킹 로봇을 네 단계(Phase 1–4)로 키워 가는 로드맵을 Isaac Sim 컨셉 영상으로 만든 코드입니다.
로봇 동작은 모두 스크립트로 짠 궤적(키프레임 + IK + 3차 보간)이고, 학습된 정책이 아닙니다.

영상은 저장소에 넣지 않고 **[Releases](../../releases)** 에 올렸습니다.
처음 보신다면 `roadmap_reel_phase1-4_ko_narr.mp4`(한국어 음성과 자막, 5분 2초)부터 보시면 됩니다.

## 단계별 내용

| Phase | 하드웨어 | 하는 일 | 스크립트 |
|---|---|---|---|
| 1 · 데스크 양팔 | SO-ARM101 ×2 (보라) · reBot Arm B601-DM ×2, 벤치 2개 | 피킹 → SKU 태그 스캔 → 핸드오버 → 적재 | `phase1_duo.py`, `concept_cell.py`, `rebot_cell.py` |
| 2 · 모바일 양팔 | XLeRobot 스타일 3단 카트 + SO-ARM101 ×2 | 스테이션 이동 → 같은 작업 → 이탈 | `phase2_xlerobot.py` |
| 3 · 컨베이어 스테이션 | RB-Y1 모델 + 퀵 툴 체인저 (그리퍼 ↔ 흡착) | 입고 토트 스캔 → 툴 교체 → 주문 토트 → PLC 배출 | `phase3_conveyor.py`, `phase3_conveyor_render.py` |
| 4 · 툴 확장 + 다대 운용 | Phase 3 로봇 ×3, 툴 6종, 스테이션 2곳, 충전기 2대 | 툴 매칭 배차 · 배터리 기반 로봇 교대 | `phase4_fleet.py`, `phase4_fleet_render.py` |

Phase 4는 더 비싼 손을 다는 대신, Phase 3와 같은 하드웨어에 툴과 로봇 대수를 늘리는 방향입니다.
다관절 핸드는 아직 정하지 않았고, 하게 되면 Phase 5 후보입니다.

## 파일 구성

- `phase*.py`
  - 각 Phase의 시나리오와 궤적 계획을 담고 있습니다.
  - `--plan-only`로 돌리면 렌더 없이 충돌과 타이밍만 검사합니다.
- `*_render.py`
  - Isaac Sim 렌더러입니다. 장면, 카메라, 화면 글자를 만듭니다. 화면 글자는 한국어판과 영어판이 따로 나옵니다.
- `hw_details.py`
  - 카메라 본체, 마스트, 케이블, 표지판 같은 보이는 하드웨어를 만듭니다.
- `warehouse_env.py`
  - 창고 배경입니다. Isaac Sim 기본 에셋을 씁니다.
- `urdf_kin.py`
  - URDF 순기구학과 IK 계산입니다.
- `make_reel.py`
  - Phase별 영상과 타이틀 카드를 이어 붙여 로드맵 릴을 만듭니다. ffmpeg로 CPU에서 돌아갑니다.
- `narrate_reel.py`
  - 내레이션 음성과 자막을 만듭니다.
  - 음성은 로컬 TTS인 Supertonic으로 만들고, 외부 서비스를 쓰지 않습니다.
  - 대사와 타이밍도 이 파일에 들어 있습니다.
- `out_*/review_*.md`
  - 렌더할 때마다 쓴 자체 리뷰 기록입니다.
- `assets/`
  - 로봇 모델 파일입니다. 출처와 라이선스는 아래에 있습니다.

## 실행

```bash
# Isaac Sim 5.1 + Isaac Lab 2.3.2 환경
OMNI_KIT_ACCEPT_EULA=YES ~/isaaclab_ws/venv/bin/python phase4_fleet.py --plan-only       # 계획 검사만
OMNI_KIT_ACCEPT_EULA=YES ~/isaaclab_ws/venv/bin/python phase4_fleet_render.py             # 렌더 (GPU)

python3 make_reel.py                               # 릴 합치기 (ffmpeg)
~/tts_venv/bin/python narrate_reel.py ko           # 한국어 음성과 자막 (pip install supertonic)
```

Isaac 프로세스는 한 번에 하나씩만 돌리세요.

## 로봇 모델 출처

| 모델 | 출처 | 라이선스 |
|---|---|---|
| RB-Y1 | RainbowRobotics/rby1-sdk 공식 URDF | Apache-2.0 |
| reBot Arm B601-DM | Seeed-Projects/reBot-DevArm | CERN-OHL-W-2.0 |
| SO-ARM101 | TheRobotStudio/SO-ARM100 저장소의 SO101 URDF (onshape-to-robot 생성) | Apache-2.0 (원 저장소) |

각 모델 폴더의 README와 라이선스 파일을 그대로 두었습니다. 창고 배경과 소품은 NVIDIA Isaac Sim 에셋 팩을 수정하지 않고 참조합니다.
