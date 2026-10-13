# 보행 + 뎁스/IMU 융합 실험 (run_walk_fusion.py)

작성: 김미송 · 2026-10-13 · 브랜치 `misong/walk-fusion`

## 한 줄 요약

강연경의 6족 삼각 보행(`rospider_wasd.py`)을 김송연의 뎁스 카메라 + IMU 융합 데모(`run_fusion_demo.py`, Isaac Lab)에 합쳐서,
**로봇이 걸어가는 동안** 장애물 판정이 되는지 확인했다.
뎁스 카메라만 쓰면 바닥을 장애물로 착각해 출발하자마자 멈추지만, IMU로 중력 방향을 보정하면 상자 앞까지 걸어가서 멈춘다.

## 왜 했나

- 팔 끝(link4)의 뎁스 카메라는 아래를 비스듬히(약 25도) 보고 있어서, 뎁스만으로는 **바닥과 장애물을 구분하지 못한다.**
- 송연이 데모는 로봇이 **가만히 서 있는** 상태에서 IMU 보정이 맞는지 확인했다.
- 우리 주제는 **이동형** 용접 로봇이라, 걸으면서 몸이 흔들릴 때도 보정이 되는지 봐야 한다.

## 파일

| 파일 | 하는 일 |
|---|---|
| `run_walk_fusion.py` | **새로 만든 파일.** 보행 + 뎁스/IMU 융합 + 자동 정지 + 계단 씬 |
| 나머지 (`fusion.py`, `rospider_cfg.py`, `extrinsics.py` 등) | 송연이 sensor_fusion 코드 그대로. `run_walk_fusion.py`가 불러다 쓴다 |
| `results/` | 아래 실험 그래프 |

원본 두 사람의 파일은 고치지 않았다.

## 실행 방법

송연이 도커 환경(Isaac Sim 5.1 + Isaac Lab 2.3.1) 컨테이너 안에서, 레포 맨 위 폴더 기준:

```bash
source /opt/isaaclab-scripts/isaac-env.sh

# 처음 1회: 메시 받기, URDF 만들기, 몸이 자유로운(float) USD 만들기
bash tasks/sensor_fusion/00_fetch_description.sh
python tasks/sensor_fusion/01_xacro_to_urdf.py
python tasks/sensor_fusion/02_urdf_to_usd.py --no-fix-base

# 실험 1: 뎁스+IMU 판정으로 정지
python tasks/sensor_fusion/run_walk_fusion.py --start_dist 1.0 --stop_on fused --ignore_impact --tag walk_fused

# 실험 2: 뎁스 단독 판정으로 정지 (비교용)
python tasks/sensor_fusion/run_walk_fusion.py --start_dist 1.0 --stop_on naive --tag walk_naive

# 실험 3: 계단 오르내리기 (창 띄움, 카메라가 로봇을 따라감)
python tasks/sensor_fusion/run_walk_fusion.py --gui --drive script --scene walkway --follow_cam --panel none \
    --stair_h 0.06 --femur_lift 0.8 --plan "stand:8,W:15,stand:1,S:15,stand:2"

# 키보드로 직접 조종 (뷰포트 클릭 후 W/A/S/D)
python tasks/sensor_fusion/run_walk_fusion.py --gui --drive keyboard
```

결과(CSV, 그래프 PNG)는 `outputs/sensor_fusion/`에 저장된다.

### 송연이 데모에서 바꾼 것

- 다리 게인을 연경 언니 값으로 맞춤 (도 단위 → 라디안 단위로 환산: stiffness 57.3, damping 1.15, 최대 토크 2.0 N·m)
- 보행 제어 60 Hz (물리 120 Hz, 2스텝마다 1번) — `rospider_wasd.py`와 같음
- `--scene walkway`: 연경 언니와 같은 계단(높이·단 수·깊이 조절 가능) + 경사로
- 정답 거리 `d_true`를 같이 기록 (카메라 → 상자 앞면 수평거리)

## 결과

### 실험 1·2: 상자 1 m 앞에서 출발해 전진, DANGER 판정에서 정지

| | 뎁스 + IMU 융합 | 뎁스 단독 |
|---|---|---|
| 멈춘 시점 | 걷기 시작 후 **5.0초** | **1.0초** (출발 직후) |
| 전진 거리 | **0.72 m** | **0 m** |
| 멈췄을 때 실제 거리 | 상자 **0.41 m** 앞 | 상자 **1.13 m** 앞 |
| 판정 변화 | CLEAR → WARN → DANGER | 처음부터 DANGER |
| 걷는 중 최대 기울기 | 1.2도 | 0.1도 |

**뎁스 단독 (`walk_naive_plot.png`)**

![depth only](results/walk_naive_plot.png)

- 주황선(d_naive)이 처음부터 끝까지 **0.078 m**로 고정. 카메라 바로 앞 바닥을 장애물로 본 것이다.
- 그래서 실제로는 1.13 m(검은선) 떨어져 있는데도 맨 아래 판정이 처음부터 DANGER → 출발하자마자 정지.
- 같은 순간 융합 거리(파란선)는 약 1.0 m로 실제와 가깝고 판정도 CLEAR였다.

**뎁스 + IMU 융합 (`walk_fused_plot.png`)**

![depth + IMU](results/walk_fused_plot.png)

- 맨 위: 융합 거리(파란선)가 실제 거리(검은선)와 **나란히** 줄어든다. 처음부터 끝까지 약 **13 cm 짧게** 일정하게 차이 난다.
- 맨 아래: 판정이 CLEAR → WARN(약 3.3초) → DANGER(5.0초) 순서로 바뀌고 정지했다.
- 가운데: 평지 보행에서 pitch는 약 -1~0.5도, roll은 ±0.5도로 걸음마다 규칙적으로 흔들린다.
- **고정 영역(초록, d_roi)의 문제**: 상자가 가까워져 카메라의 고정된 영역 밖(아래)으로 빠지자, 약 4.9초에 거리가 0.9 m로 튀고 판정이 **CLEAR로 돌아갔다.** 실제로는 상자가 0.4 m 앞에 있는데 "안전"이라고 판단한 것이다. 융합은 이때도 DANGER를 유지했다.

### 실험 3: 계단 오르내리기 (`walk_stairs_plot.png`)

한 단 6 cm, 4단 계단을 15초 올라갔다가 15초 뒤로 내려옴 (상자 없음, 정지 기능 끔).

![stairs](results/walk_stairs_plot.png)

- 가운데 그래프: 계단을 오르내릴 때 pitch가 **최대 약 -33도**, roll이 **±15도**까지 흔들렸다. IMU가 몸의 기울기를 제대로 잡고 있다.
- 맨 아래 그래프: 융합 판정이 자주 **STOP_IMPACT**로 바뀐다. 장애물 때문이 아니라 **발이 계단에 닿는 충격**이 충돌 기준(6 m/s²)을 넘은 것이다.
- 뎁스 단독(주황)은 여기서도 내내 DANGER.
- 고정 영역(초록, d_roi)은 몸이 기울 때마다 크게 튄다(1~2 m 이상). 기울기를 보정하지 않으면 거리 추정이 불안정하다는 뜻이다.

## 알게 된 것 / 남은 문제

1. **IMU 보정은 이동 중에도 필요하다.** 뎁스 단독은 카메라가 아래를 보는 구조상 출발조차 못 하고, 고정 영역 방식은 장애물이 가까워지면 오히려 놓친다(CLEAR로 돌아감).
2. **충격 판정 기준을 걷기에 맞게 바꿔야 한다.** 지금 기준(6 m/s²)이면 걸을 때 발 착지마다 STOP_IMPACT가 뜬다. 실험 1에서는 `--ignore_impact`로 껐다.
3. **융합 거리가 실제보다 일정하게 약 13 cm 짧다.** 걷기 전(서 있을 때)부터 같은 차이가 나고 걷는 동안에도 그대로라서, 보행 흔들림 때문은 아니다. 송연이 정지 실험(몸 20도 숙임)에서는 차이가 4 cm였으므로, 카메라 각도에 따라 달라지는 **기준점 차이**(거리를 카메라 위치에서 재는지, 화면상의 어느 점에서 재는지)일 가능성이 크다. 가깝게 잡는 쪽이라 안전한 방향이지만 원인 확인이 필요하다.
4. **계단 높이 6 cm에서 몸이 최대 33도까지 기울었다.** 8 cm 이상은 다리 드는 높이(`--femur_lift`)나 보행 속도 조정이 필요해 보인다. 송연이 계단(`--scene stairs`, 한 단 깊이 14 cm)은 걸어서 오르기엔 좁다.

## 다음 할 일

- LeRobot 0.6.0 데이터셋에 뎁스(+RGB, 관절, IMU, 행동)를 저장하는 수집기로 확장 (회의 1순위)
- 연경 언니 용접 스크립트와 합쳐서 "걸어가서 용접" 데이터 쌓기
