# RoSpider: 6족 이동형 용접 로봇

용접 현장까지 직접 걸어가서, 스스로 자리를 맞추고 용접선을 따라가는 6족 보행 로봇입니다.
실제 용접 대신 **레이저 포인터로 용접선을 긋는 것**으로 용접 동작을 보여 줍니다.

<p align="center"><img src="docs/media/laser_real.gif" width="560" alt="레이저로 용접선 긋기"></p>

- 한성대학교 기업연계 캡스톤 · **주식회사 로보시지** 과제
- 팀 **SpiderX**: 강연경 · 김송연 · 김미송
- 발표 영상: [로스파이더_발표영상.mp4](https://drive.google.com/file/d/1LhZDBvwPW0fz5sy_GhzFyZGHvn32lzHD/view)
- 영상 자료 (강화학습 결과, 실물 시연, 대시보드 녹화): [Google Drive](https://drive.google.com/drive/folders/1Otf_2BXkrkk4LR_09wLDZ5LJxUTkRNha)

---

## 왜 걷는 용접 로봇인가

공장의 고정형 용접 로봇은 팔이 닿는 곳까지만 용접할 수 있습니다. 실제 현장에는 계단, 배관, 사람이 들어가기 힘든 좁은 공간이 있어서,
로봇이 **직접 걸어가서 용접 위치를 찾는 것**이 필요합니다.

## 동작 흐름

<p align="center"><img src="docs/media/flow_3d.gif" width="560" alt="동작 흐름"></p>

```
걷기 (강화학습 보행)
  → 벽의 큰 아르코 마커를 보며 판 앞까지 접근
  → 판의 작은 아르코 마커로 각도 · 좌우 · 거리 보정 (목표 30 cm)
  → 앉고 다리 토크 풀기
  → 레이저를 끈 채 용접선을 훑으며 모서리 높이 측정
  → 레이저 켜고 한 번에 긋기
  → 팔 접고 토크 풀기
```

## 1. 코스

실제 공사 현장을 떠올려 방지턱, 배관(철근), 그레이팅 계단, ㄴ자 용접판을 직접 설계하고 만들었습니다.

<p align="center"><img src="docs/media/course.jpg" width="560" alt="코스"></p>

## 2. 보행: 시뮬레이션 강화학습 → 실물

Isaac Sim에서 여러 대를 동시에 학습시키고, 계단 높이를 섞어 가며 다시 학습했습니다.
박자는 박자신호기에 맡기고 강화학습은 보정만 하도록 나눈 구조로 계단을 오르고, 직진 · 정지 · 회전 명령을 따라갑니다.

| 여러 대 동시 학습 | 계단 오르기 | 직진 · 정지 · 회전 |
|:---:|:---:|:---:|
| <img src="docs/media/sim_swarm.gif" width="260"> | <img src="docs/media/sim_stairs.gif" width="260"> | <img src="docs/media/sim_commands.gif" width="260"> |

학습한 정책을 실물 로봇에 옮겨, 방지턱 · 배관 · 계단을 넘어 판까지 걸어갑니다.

<p align="center"><img src="docs/media/walk_real.gif" width="560" alt="실물 보행"></p>

## 3. 인식과 위치 보정

팔에 달린 뎁스 카메라로 벽의 큰 아르코 마커(15 cm)를 보며 판 앞까지 접근하고,
판의 작은 마커(3.5 cm)로 각도 · 좌우 · 거리를 맞춥니다. 그다음 레이저를 끈 채 용접선을 훑어 모서리 높이를 잽니다.

<p align="center"><img src="docs/media/seam_detect.jpg" width="480" alt="용접선 찾기"></p>
<p align="center"><sub>로봇 카메라로 본 작은 마커와 용접선 찾기 결과</sub></p>

## 4. 레이저 용접

위치가 맞으면 앉아서 다리 힘을 풀고, 그리퍼로 레이저 버튼을 눌러 용접선을 한 번에 긋습니다. 끝나면 팔을 접고 토크를 풉니다.

## 5. 실시간 대시보드

시연하는 동안 로봇 상태를 브라우저에서 실시간으로 봅니다. 로봇 카메라(마커 인식), 뎁스, 코스 맵 위 위치, 판단 단계, 서보 온도가 함께 표시됩니다.

<p align="center"><img src="docs/media/dashboard.jpg" width="760" alt="실시간 대시보드"></p>

## 결과 (실물)

- 판 앞에서 시작: **4번 연속 성공** (2026-12-19)
- 그은 선과 실제 모서리의 차이: 평균 -2.2 ~ +0.3 화소, 가장 벌어진 곳 6.4 화소 (1 화소 ≈ 1 mm)
- 코스 처음부터 걷기 → 보정 → 긋기까지 전체 시연 성공 (2026-12-21)

## 하드웨어

| 항목 | 내용 |
|---|---|
| 로봇 | Hiwonder ROSpider (Jetson Orin Nano, Ubuntu 22.04, ROS2 Humble) |
| 다리 | 18 자유도 (서보 1~18) |
| 팔 | 5축 + 그리퍼 (서보 19~23, 그리퍼 24로 레이저 버튼을 누름) |
| 카메라 | Aurora930 Pro 뎁스 카메라 (팔에 장착) |
| 마커 | AprilTag 36h11, 벽 큰 마커 ID 2 (15 cm), 판 작은 마커 ID 1 (3.5 cm) |

## 폴더 구조

| 폴더 | 내용 |
|---|---|
| [`real_robot/`](real_robot/README.md) | **실물 로봇 코드** (젯슨에서 실행) |
| `real_robot/rl3p/` | 강화학습 보행 정책과 실행 코드 (`deploy_safe.py`) |
| `real_robot/aruco_stop/` | 마커 인식, 접근, 위치 보정 |
| `real_robot/laser/` | 레이저 켜기/끄기, 용접선 긋기, 팔 접기, 온도 감시, 최종 실행 `run_final.sh` |
| `real_robot/dashboard/` | 시연용 웹 대시보드 (`http://<로봇 IP>:8765`) |
| `scripts/` | Isaac Sim 5.1 시뮬레이션 (URDF 변환, 뎁스 카메라, 용접 장면, 자동 용접) |
| `weld_demo/` | 시뮬레이션 용접 데모 |
| `rospider_urdf_ready/` | 걷기용 URDF와 WASD 걷기 스크립트 |
| [`GUIDE.md`](GUIDE.md) | Isaac Sim 설치와 걷기 확인 방법 |

## 실행 (실물)

노트북과 로봇이 같은 와이파이에 있어야 합니다. 자세한 내용은 [real_robot/README.md](real_robot/README.md)에 있습니다.

```bash
# 노트북에서
bash real_robot/demo.sh install   # 처음 한 번: 코드를 로봇에 올림
bash real_robot/demo.sh           # 판 앞 30 cm에서 시작 (가장 안정적)
bash real_robot/demo.sh walk      # 코스 처음부터 걷기

# 또는 로봇에 ssh로 들어가서
bash ~/laser/run_final.sh         # 판 앞에서 시작
bash ~/laser/run_final.sh walk    # 코스 처음부터
```

시작 전 확인할 것:
- 배터리 11.4 V 이상 (`ros2 topic echo --once /ros_robot_controller/battery`)
- 연달아 돌릴 때는 서보가 식은 뒤에 (다리 서보 35°C 아래)
- 멈출 때는 **메인 전원**을 끕니다. Ctrl+C나 와이파이가 끊겨도 로봇은 계속 움직입니다.
- 앉은 뒤에는 레이저가 켜지니 판을 들여다보지 않습니다.

## 시뮬레이션 (Isaac Sim 5.1)

```bash
source env_isaacsim51/bin/activate
python scripts/import_urdf.py                                   # URDF → USD
python scripts/auto_weld.py --headless --seam-z 0.15 --save     # 탐색 → 접근 → 재측정 → 용접
```

| 파일 | 하는 일 |
|---|---|
| `scripts/import_urdf.py` | `rospider.urdf` → `usd51/rospider.usd` |
| `scripts/camera_test.py`, `capture_rgbd.py` | 손목 카메라 RGB/depth 저장 |
| `scripts/weld_scene.py` | ㄴ자 판, 용접선 장면 |
| `scripts/verify_depth_seam.py` | depth로 찾은 용접선 위치 검증 |
| `scripts/auto_weld.py`, `auto_weld_batch.py` | 자동 용접과 반복 실험 |
| `scripts/obstacle_sweep.py` | 장애물 높이별 보행 실험 |
| `rospider_urdf_ready/rospider_wasd.py` | WASD 걷기, 계단 · 경사로 |

메시는 [hiwonder/ROSpider](https://github.com/hiwonder/ROSpider)의 `src/simulations/rospider_description/meshes`를 `meshes/`에 두고 사용합니다. USD 파일은 용량 때문에 저장소에 없습니다.

## 한계와 다음 단계

- 코스 처음부터 걷는 실행은 판 앞에서 시작하는 것보다 덜 안정적입니다 (마커를 놓치거나 서보 응답이 빠지는 경우).
- 실제 용접 토치 대신 레이저 포인터를 씁니다.
- 다음 단계: 모은 레이저 긋기 데이터로 VLA 학습, 위빙 · 원형 파이프 같은 다른 용접선, 실제 용접 토치 장착.

## 관련 저장소

- [cosmo0511/hiwonder-rospider](https://github.com/cosmo0511/hiwonder-rospider): 원래 보행 · 마커 코드
- [hiwonder/ROSpider](https://github.com/hiwonder/ROSpider): 제조사 공식 저장소
