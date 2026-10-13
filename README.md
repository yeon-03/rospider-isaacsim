# rospider-isaacsim

Hiwonder RoSpider(6족 + 팔)가 걸어가서 용접선을 찾고 팔로 따라가는 동작을 Isaac Sim 5.1에서 구현하는 중이다.
실제 용접은 아니고, 용접봉 끝이 용접선을 따라가는지만 본다.

## 파일

실행 전에 `source env_isaacsim51/bin/activate`. `--headless`나 headless 전용 스크립트는 앞에 `OMNI_KIT_ACCEPT_EULA=YES`를 붙인다.

| 파일 | 하는 일 | 실행 예시 |
|---|---|---|
| `rospider_urdf_ready/rospider_wasd.py` | WASD 걷기, 계단과 경사로 | `python rospider_urdf_ready/rospider_wasd.py rospider_urdf_ready/rospider/rospider.usd` |
| `scripts/import_urdf.py` | `rospider.urdf` → `usd51/rospider.usd` (headless) | `python scripts/import_urdf.py` |
| `scripts/camera_test.py` | 손목 카메라 부착, RGB/depth 저장 테스트 (headless) | `python scripts/camera_test.py` |
| `scripts/capture_rgbd.py` | 손목 카메라 RGB + depth 한 프레임 저장 (headless) | `python scripts/capture_rgbd.py --weld --out out/capture_rgbd_weld` |
| `scripts/weld_scene.py` | ㄴ자 판, 용접선, 용접봉 장면 | `python scripts/weld_scene.py --headless --seam-z 0.15` |
| `scripts/check_ik_reach.py` | 팔이 용접선에 닿는지 계산 | `python scripts/check_ik_reach.py --heights 0.05 0.15 0.25` |
| `scripts/pose_teach.py` | 걸으면서 팔 자세를 잡아 `out/poses.json`에 저장, 재생 | `python scripts/pose_teach.py --replay` |
| `scripts/verify_depth_seam.py` | depth로 구한 용접선 위치를 실제 좌표와 비교 (headless) | `python scripts/verify_depth_seam.py --heights 0.15 --dists 0.8 --save` |
| `scripts/auto_weld.py` | 탐색 → 걸어서 접근 → 재측정 → 용접 | `python scripts/auto_weld.py --headless --seam-z 0.15 --start-dist 1.0 --save` |
| `scripts/auto_weld_batch.py` | `auto_weld.py`를 높이별로 반복 실행, 성공률 정리 | `python scripts/auto_weld_batch.py --heights 0.15 0.25 --runs 5` |

`auto_weld.py`와 `verify_depth_seam.py`는 `out/poses.json`의 자세를 읽는다. 먼저 `pose_teach.py`로 만든다.

## 지금 되는 것

- 걷기 (W/A/S/D), 계단과 경사로 오르기
- 깊이 카메라 RGB/depth 저장
- 용접선 높이 15cm, 25cm에서 시뮬 자동 용접

## 아직 안 되는 것

- 실물 로봇에서 확인한 것은 없다. 전부 시뮬 결과다.
- 용접선은 빨간 선을 색으로만 찾는다.
- 용접선 높이 5cm는 실패한다 (팔 도달 거리).
- 반복 실행 안정성은 확인하지 않았다.
- IMU가 없다. 몸 위치와 방향은 시뮬 값을 그대로 쓴다.

## 준비물

- Isaac Sim 5.1 (설치 방법은 GUIDE.md)
- 메시: [hiwonder/ROSpider](https://github.com/hiwonder/ROSpider)의 `src/simulations/rospider_description/meshes`를 받아 `meshes/`에 둔다.
- USD: 용량 때문에 레포에 없다. 걷기용 `rospider_urdf_ready/rospider/`는 따로 전달한다. `usd51/rospider.usd`는 `import_urdf.py`로 만든다.

## 설치와 걷기 확인

[GUIDE.md](GUIDE.md)

## 센서 융합 (뎁스 + IMU), Docker 환경

[cosmo0511/hiwonder-rospider](https://github.com/cosmo0511/hiwonder-rospider)에서 옮겨 온 부분이다. 위 용접 스크립트와는 따로 돈다.

| 경로 | 내용 |
|---|---|
| `tasks/sensor_fusion/` | 걸으면서 뎁스 + IMU로 전방 장애물 판단, WASD 조종. [README](tasks/sensor_fusion/README.md), 작업 메모와 함정 표는 [CLAUDE.md](tasks/sensor_fusion/CLAUDE.md) |
| `docs/sensor_fusion_manual.md` | 전체 설명 (시나리오, 좌표계, 실행, 결과, 한계) |
| `docker/isaaclab/` | Isaac Sim 5.1 + Isaac Lab 2.3.1 Docker 환경. 시작은 [QUICKSTART](docker/isaaclab/QUICKSTART.md) |

로봇 에셋은 `bash tasks/sensor_fusion/00_fetch_description.sh`로 받는다 (`assets/`, 커밋 안 함).
