# RoSpider 프로젝트 컨텍스트

## 목표
이동형 용접 로봇 VLA (실제 용접 아님). 용접봉 끝(weld_tip)이 용접선에 닿으면 비드가 생성되는 방식으로 표현.
- 환경: ㄴ자 철판(안쪽 모서리가 용접선), 이후 원형 파이프
- 순서: 일자 용접 데이터 → 로봇 위치 바꿔 가며 추가 → 거리 두고 다가가서 용접 → 학습/추론
- 걷기(WASD)는 후순위. 용접 가능한 장면 구성이 우선.
- 사용자: 연경 (한성대, 시뮬/보행 담당). 한국어로, 짧고 직접적으로 답할 것. AI 같은 말투 금지.

## 환경
- MSI 학교 공용 노트북, Ubuntu 22.04 듀얼부팅 (Windows 11 같이 있음)
- 디스크/파티션/Windows 영역은 절대 건드리지 말 것. rm, sudo, 파티션 명령은 반드시 확인받을 것.
- GPU: RTX 4060 Laptop 8GB, 드라이버 580.178.04 (595에서 내림, 이유는 아래)
- ROS2 Humble (/opt/ros/humble), 워크스페이스 ~/ros2_ws (튜토리얼 simulations 패키지 빌드 완료)
- ROS는 .bashrc에 넣지 않음. Isaac Sim 터미널에서는 ROS를 source하지 말 것 (시스템 ROS는 Python 3.10, Isaac Sim 5.1은 3.11이라 충돌).
- 팀 표준(환경 통일): ROS2 Humble / Isaac Sim 5.1 / Isaac Lab 2.3.x / PyTorch 2.7.0 / CUDA 12.8 / Python 3.11. 앞으로 작업은 이 환경에서 할 것.
- ~/rospider/env_isaacsim51: env_isaacsim51 (Python 3.11, isaacsim 5.1.0, torch 2.7.0+cu128, numpy 1.26.0) 생성 완료, rospider_wasd.py 걷기와 그리퍼 고정 확인. 실행: source env_isaacsim51/bin/activate && isaacsim
  (2026-10-07 설치 완료. torch 2.7.0+cu128, CUDA 12.8, RTX 4060 인식 확인)
  드라이버는 580 계열을 유지할 것. 595.91.07에서는 5.1이 시작 직후 librtx.scenedb.plugin.so에서 Segmentation fault (2번 재현, NVIDIA 포럼에도 보고됨). 2026-10-07에 `sudo apt install nvidia-driver-580`으로 580.178.04로 내린 뒤 headless 실행(물리 스텝 + 렌더) 정상 확인. 드라이버를 595 이상으로 올리지 말 것.
  headless 실행 때는 OMNI_KIT_ACCEPT_EULA=YES 필요 (사용자가 동의함).
  주의: uv에서 `uv pip install -U torch...`는 의존성까지 전부 올려서 numpy 2.x 등으로 바뀌고 Isaac Sim 고정 버전과 충돌함. 다시 깔 때는 -U를 빼거나, 설치 후 `uv pip check`로 확인하고 numpy==1.26.0 pillow==11.3.0 markupsafe==2.1.3 filelock==3.13.1 fsspec==2024.6.1 networkx==3.3 sympy==1.13.3 typing-extensions==4.12.2로 되돌릴 것.
- ~/rospider/IsaacLab: Isaac Lab v2.3.1 태그 clone. env_isaacsim51에는 Isaac Lab 미설치 (IsaacLab/ 소스 폴더만 있음). 설치는 W3 이후.
  주의: 그냥 ./isaaclab.sh --install 하면 (1) flatdict 빌드 실패로 isaaclab 본체가 빠지고 (2) RL 프레임워크 단계에서 torch를 최신(2.14)으로 올리려 함.
  해결: PIP_CONSTRAINT로 torch==2.7.0 torchvision==0.22.0 numpy==1.26.0 pillow==11.3.0 고정하고 실행, 이후 `pip install flatdict==4.0.1 --no-build-isolation` (setuptools<81 필요) → `pip install -e IsaacLab/source/isaaclab`.
  남은 버전 경고(uv pip check): click/psutil/idna는 Isaac Sim 고정 버전에 맞춰 둬서 huggingface-hub, wandb, ipython, httpx2가 더 높은 버전을 요구한다고 나옴. starlette도 fastapi와 안 맞음. 실제 문제가 되는지는 미확인.
- CUDA 12.8은 cu128 휠에 포함. 시스템 CUDA toolkit은 따로 설치하지 않음.
- ~/rospider/env_isaaclab: Python 3.12, isaacsim 6.0.0 (pip). 이전에 쓰던 환경으로 팀 표준 아님. 새 작업에는 쓰지 말 것.

## 파일
- ~/rospider/rospider.urdf (메시 상대경로 meshes/...), ~/rospider/meshes/
- GUI import 결과: ~/rospider/rospider/rospider.usda
- Windows 쪽 기존 작업물: C:\Users\mison\Downloads\rospider_urdf_ready\ (rospider_wasd.py, rospider_walking_v2.usd)
  → Ubuntu에서 NTFS 파티션을 읽기 전용(ro)으로 마운트해서 복사만 할 것. 이 스크립트는 5.1/Windows 기준이라 경로와 API 수정이 필요.

## 로봇 구조 (URDF 기준)
- 다리 18 revolute: {coxa,femur,tibla}_{LF,LM,LR,RF,RM,RR}_joint ('tibla'는 원본 오타, 그대로 사용)
- 팔 5: joint1~joint5, 그리퍼 6: r_joint, l_joint, l_in/l_out/r_in/r_out_joint (mimic 가능성)
- 링크 연결: base_footprint → base_link → link1 → link2 → link3 → link4 → link5 → end_effector_link
- 뎁스 카메라: link4 → camera_connect_link → depth_cam_link → depth_cam_frame (팔에 붙어 있음)
- USD prim 경로는 importer 버전마다 다름. 5.1 경로는 아래 "5.1 작업물" 참고.

## 실제 로봇 하드웨어 (Hiwonder ROSpider, 2026-10-07 제품 페이지/공식 위키 확인)
- 제품: https://www.hiwonder.com/products/rospider / 문서: https://docs.hiwonder.com/projects/ROSpider/en/jetson-orin-nano-version/
- 실물 OS: Ubuntu 22.04 + ROS2 Humble. 다리 18DOF, 팔 6DOF(팔 5 + 그리퍼), 버스 서보(HX-12H, HTS-20H, HX-35H), LiDAR STL-19P D500, 무게 3.2kg.
- 뎁스 카메라: Aurora930 Pro (구조광). Aurora930 Pro 사양표 기준 RGB/Depth 640x400, 화각 가로 74°, 세로 약 50.4°, 측정 거리 15~300cm, 12fps, 정확도 8mm@1m, baseline 40mm.
  메모: Hiwonder 위키 값은 H71° x V46°, 30~300cm, 5~15fps로 다름 (https://wiki.hiwonder.com/projects/Aurora930-Pro/en/latest/docs/1.Introduction_to_Depth_Camera.html).
- 주의: depth는 15cm 미만에서 안 나옴. 손목 카메라라 용접 중(근접)에는 depth가 비는 구간이 생길 수 있음. 시뮬 카메라도 이 사양(해상도, FOV, 0.15~3m)에 맞출 것.
- 공식 문서에는 MoveIt/Gazebo 시뮬만 있고 Isaac Sim, 텔레오퍼레이션, 모방학습/VLA 항목은 없음.

## 이전에 확인된 것 (Windows, Isaac Sim 5.1)
- URDF import 때 Moveable Base + Ignore Mimic 필수. 안 하면 몸통 고정/불안정.
- 좌우 coxa 부호를 반대로 해야 직진.
- 서보 게인은 기존 스크립트 값 사용 (KD 0.02, MAX_TORQUE 2.0 등). 임의로 10/1 같은 값 쓰지 말 것.
- GUI에서 Play만 하면 안 움직임. 스크립트(standalone)가 게인과 걸음을 넣어 줘야 함.

## 걷기 스크립트 (rospider_urdf_ready/rospider_wasd.py)
- Windows + Isaac Sim 5.1에서 만들어서 동작 확인한 standalone 스크립트. Ubuntu로 복사해 옴 (원본은 Windows 파티션에서 읽기 전용으로만 복사, 마운트는 해제함).
- 실행: source env_isaacsim51/bin/activate && python rospider_urdf_ready/rospider_wasd.py /home/yeon/rospider/rospider_urdf_ready/rospider/rospider.usd
  (USD 경로를 인자로 받음. 코드 안 기본 경로는 C:\ 라서 인자로 넘길 것)
- 시작은 `from isaacsim import SimulationApp`. WASD 조종, 격자 바닥(USE_ENV, 인터넷 필요), 카메라 추적, 계단과 경사로 옵션 포함.
- 튜닝 값(스크립트 위쪽): GAIT_HZ=1.2, COXA_AMP=0.35, FEMUR_LIFT, TIBIA_LIFT, SMOOTH, KP=1.0 / KD=0.02 / MAX_TORQUE=2.0 (드라이브 단위는 degree 기준). 계단은 STAIR_H, 경사는 RAMP_DEG.
- 걷기 USD에는 그리퍼 관절 5개에 mimic이 남아 있고, rospider_wasd.py가 실행 때 제거한 뒤 그리퍼 6개를 fixed joint로 고정함 (걷기 중 떨림 없음 확인). 걷기에는 이 파일(rospider_urdf_ready/rospider/rospider.usd)을 쓰고, 용접 장면(GUI에서 직접 import한 rospider/rospider.usda)과는 별개임.
- 5.1(Windows)에서 검증한 코드. Ubuntu 22.04 + env_isaacsim51(5.1)에서 rospider_wasd.py로 W/A/S/D 걷기 확인함 (2026-10-09). 6.0(env_isaaclab)은 임시 환경이라 팀 표준이 아님. 에러 나면 해당 줄만 최소 수정하고 원본은 보존할 것.
- 이 스크립트의 걷는 로직(좌우 coxa 부호 반대, tripod 걸음)은 건드리지 말 것.

## 5.1 작업물 (2026-10-07, Ubuntu + Isaac Sim 5.1 headless에서 검증)
- scripts/import_urdf.py: rospider.urdf → usd51/rospider.usd. Moveable Base, Ignore Mimic, merge_fixed_joints 끔(프레임 링크 유지).
  5.1 importer 결과는 prim이 평평함: /rospider/<링크명> (예: /rospider/end_effector_link, /rospider/depth_cam_frame). articulation root는 /rospider/base_footprint. revolute 29개.
  6.0에서 보던 /rospider/Geometry/base_footprint/base_link/... 중첩 경로는 5.1에서는 안 맞음.
- 질량 0 링크 문제: URDF에서 질량이 없는 프레임 링크(base_footprint, depth_cam_frame, end_effector_link, lidar_frame)는 PhysX가 1kg씩으로 채움.
  팔 끝에 2kg이 붙어서 팔이 처지고(-45° 목표가 -115°), 목표를 한 번에 주면 로봇이 뒤집혔음. import 스크립트에서 1e-4kg으로 고정해 해결.
  Windows에서 만든 rospider_urdf_ready/rospider/rospider.usd에도 같은 문제가 있는지는 확인 안 함.
- scripts/camera_test.py: /World/rospider/depth_cam_frame/depth_camera 에 Aurora930 Pro 사양(640x400, HFOV 71°) 카메라 부착, RGB + depth(distance_to_image_plane, m) 저장 → out/camera_test/. (camera_test.py가 쓴 위키 값. 현재 기준은 데이터시트 74°x51°)
  depth_cam_frame은 ROS 광학 프레임(+Z 전방)이 맞음. USD 카메라는 X축 180° 회전으로 붙임. 저장된 이미지로 방향(위아래, 좌우) 확인함. 그리퍼 끝이 화면 아래쪽에 보임.
  HFOV 74°에서 정사각 픽셀 기준 VFOV는 약 50.4° (사양표는 51°).
- 팔: joint2~4는 축이 -y라서 음수 각도가 앞으로 숙이는 방향. 0이면 팔이 수직. 어깨(joint2) 높이 약 0.26m, 어깨에서 end_effector_link까지 최대 약 0.29m.
  카메라에서 end_effector_link까지 약 8cm라 용접 중에는 용접 지점이 depth 최소 거리(15cm) 안쪽에 들어옴.
- 팔 관절 게인은 임시로 다리와 같은 값(KP 1.0, KD 0.02, MAX_TORQUE 2.0)을 씀. 실물 팔 서보 기준 값은 미확인.
- 팔 목표는 천천히 올릴 것(테스트에서는 3초 램프).
- URDF 질량 합은 1.66kg, 실물은 3.2kg (2026-10-31 확인). 원인: URDF 질량이 실측값이 아니라 CAD 부피 x 1.0 g/cm³(SolidWorks 기본 밀도)로 계산된 값.
  메시 부피로 역산하면 base_link, 다리 링크, lidar, imu가 전부 정확히 1.00 g/cm³ (예: base_link 425cm³ → 427g). 팔/그리퍼는 0.6~1.8로 섞여 있음.
  Hiwonder 공식 GitHub(Hiwonder/ROSpider, rospider_description)의 URDF도 같은 값이라 우리가 바꾼 게 아님.
  서보(금속 기어), 배터리, 보드가 플라스틱 1.0 밀도로 들어가서 가볍게 나옴.
  추가로 end_XX(발끝) 6개는 tibla 메시를 같은 위치에 복제한 것이라 정강이 질량 32g x 6이 두 번 들어가 있었음.
- 실물 질량 URDF (2026-10-31): `python3 scripts/make_mass_urdf.py` → rospider_mass.urdf (총 3.2kg).
  end_XX 중복 제거 → 관절마다 서보 점질량(다리 HX-35H 52g x18, 팔 HTS-20H 58g x3 + HX-12H 36.3g x3) → 남은 0.51kg은 base_link(배터리/보드).
  결과: 몸통 1.78 / 다리 가동부 1.05 / 팔+그리퍼+카메라 0.37 kg.
  확인된 것: 서보 단품 무게(판매처 사양), 총 3.2kg(제품 사양). 추정: 팔 서보 배치, 다리 18개가 전부 HX-35H인지(제품 페이지 원문 미확인), 배터리/보드 위치(base_link 무게중심에 둠).
  USD: `python scripts/import_urdf.py --urdf rospider_mass.urdf --out usd51/rospider_mass.usd`. Isaac에서 아직 안 돌려 봄. 무거워졌으니 기존 게인(KP 1.0, MAX_TORQUE 2.0)으로 서는지 확인 필요.
- 질량 랜덤화: scripts/mass_rand.py (numpy만, Isaac 불필요). 링크별 x0.85~1.15, base_link +(-0.15~+0.30)kg, base 무게중심 x±2/y±1.5/z±1cm, 총합 2.6~3.8kg로 제한.
  obstacle_sweep.py --mass-rand 로 시도마다 적용. 무게중심 이동(view.set_body_coms)이 5.1에서 되는지는 미확인 (실패하면 경고 찍고 질량만 흔듦).
  Isaac Lab으로 옮길 때 쓸 EventTerm 설정은 mass_rand.py 맨 위 주석에 있음 (함수 인자 미확인).

## 현재 진행
- 5.1 환경 구축, URDF import, 뎁스 카메라 부착까지 완료.
- 다음: ㄴ자 판 + seam_line을 5.1 스크립트로 만들기(팔 도달 범위 0.29m 안에 배치), end_effector_link 아래 weld_stick/weld_tip, IK로 seam_line 따라가기, 비드 생성, 데이터 저장.
- 6.0 GUI에서 만든 장면(/World/WeldJoint)과 rospider/rospider.usda는 참고용. 5.1에서는 쓰지 않음.
- GUI 화면은 Claude가 볼 수 없음. headless로 이미지를 저장하면 Claude가 직접 열어 확인할 수 있음.

## 규칙
- 되는 코드는 ~/rospider/scripts/ 아래 파일로 저장하고 git 커밋.
- 확실하지 않은 것은 추측하지 말고 확인 후 보고.
