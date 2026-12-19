# real_robot — 실물 RoSpider (젯슨) 작업

실물 로봇에서 돌리는 코드와 2026-12-12 작업 기록. 원래 보행·마커 코드(`~/rl3p`, `~/aruco_stop`)는
[cosmo0511/hiwonder-rospider](https://github.com/cosmo0511/hiwonder-rospider) `claude/dazzling-keller-0zfu5y` 브랜치의 `tasks/aruco_stop` 에 있다.
여기에는 그 위에 새로 만든 것만 둔다.

목표: 강화학습 보행(정책 3p)으로 용접판 앞까지 걸어가 위치를 맞추고, 그리퍼로 레이저 버튼을 눌러 용접선을 따라 직선을 긋는다 (실제 용접 대신 레이저).

## 최종 실행 (2026-12-19)

명령 하나로 대시보드를 켜고, 용접판 앞에서 위치를 맞춘 뒤 레이저로 용접선을 한 번에 긋고, 팔을 접어 토크를 푼다.

```bash
bash real_robot/demo.sh install   # 처음 한 번, 또는 코드를 바꿨을 때: 파일을 로봇에 올림 (rl3p 보행 코드는 따로 복사)
bash real_robot/demo.sh           # 노트북에서 실행 (로봇과 같은 와이파이, ssh 키 필요)
bash ~/laser/run_final.sh         # 또는 로봇에 접속해서 실행
```

- 시작 위치: 로봇을 작은 태그 정면, 판에서 약 30 cm 앞에 똑바로 놓는다. 보정 목표는 카메라와 태그 사이 30 cm (±1.5 cm).
- 대시보드: `http://<로봇 IP>:8765` (카메라, 단계, 서보 온도, 배터리)
- 순서: 일어서서 보정 → 앉기 → 다리 토크 풀기 → 레이저를 끈 채 훑으며 모서리 높이 7곳 재기 → 레이저 켜고 8초 동안 한 번에 긋기 → 팔 접기. 약 2분.
- 시작 전: 배터리 11.4 V 이상, 앞을 비울 것. 앉은 뒤 레이저가 켜지니 판을 보지 말 것. 연달아 그을 때는 19번이 33°C 아래로 식은 뒤에.
- 멈추기: 메인 전원. Ctrl-C 나 와이파이가 끊겨도 로봇은 계속 움직인다.

결과: 판 앞에서 네 번 연속 성공. 녹화 영상에서 모서리와의 차이는 평균 -2.2 ~ +0.3 화소, 가장 벌어진 곳 6.4 화소 (1 화소는 약 1 mm, + 가 아래).

`demo.sh walk` / `run_final.sh walk` 는 맵 처음부터 걷는데 **아직 믿을 수 없다.** 12/19 에 큰 태그를 놓치거나, 서보 응답이 빠지거나, 걷는 중 서보 보드 USB 가 끊겨서 멈췄다.
"관절 읽기 실패" 로 멈추면 온도 감시도 같이 멈출 수 있으니 바로 메인 전원을 끈다.

아래는 12/12 부터의 작업 기록이라 지금과 다른 내용이 있다.

## 파일

| 파일 | 로봇 위치 | 하는 일 |
|---|---|---|
| `aruco_stop/run_full3.sh` | `~/aruco_stop/` | `run_full2.sh` + teach 없이 작은 태그 정면·가운데로 위치 보정 (`--center --z_target`). 22번 부호 기본값 -1 |
| `laser/laser.py` | `~/laser/` | 24번 그리퍼로 레이저 켜기/끄기 (`on` / `off` / `test`). 30 아래 값은 막음 |
| `laser/servo_teleop.py` | `~/laser/` | 서보 하나를 키보드로 조금씩 (a/d ±10, A/D ±50, s 읽기, q 원위치 후 끝). `--scan` 은 응답하는 ID 찾기 |
| `laser/sweep24.py` | `~/laser/` | 서보 하나를 30칸씩 움직이며 막히는 곳 찾기 (레이저 위치 찾기용) |
| `laser/relax_legs.sh` | `~/laser/` | 걷기·추적 프로세스 끄고 다리 1~18 토크 풀고 서보 노드 다시 켜기 |
| `laser/snap.py`, `laser/cam_snap.sh` | `~/laser/` | 카메라 한 장 + AprilTag 검출 → `/tmp/snap.jpg` (안 움직임) |
| `patches/ros_robot_controller_node.patch` | (설명) | Hiwonder 서보 노드 2줄 수정 내용 |

로봇에 복사: `scp -r real_robot/laser ubuntu@10.30.13.147:~/` , `scp real_robot/aruco_stop/run_full3.sh ubuntu@10.30.13.147:~/aruco_stop/`

## 실행

로봇 기본 셸은 zsh. ROS 명령은 bash 로:
```bash
R='source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10'
cd ~/rl3p && ./walk.sh setup                     # 서보 노드 켜기 (카메라는 꺼짐)
bash -c "$R; python3 ~/aruco_stop/temp_watch.py" # 온도 · 전압 보기 (50°C 넘으면 중단)
bash ~/aruco_stop/run_full3.sh 0.47 -1 3p -1 0.5 0.40   # 걷기 + 위치 보정 (정지거리, 21부호, 정책, 22부호, 22번 몫, 목표거리)
bash ~/laser/relax_legs.sh                       # 끝나면 바로 다리 토크 풀기
bash -c "$R; python3 ~/laser/laser.py on"        # 레이저 켜기 (off 로 끄기)
```

## 확인한 값 (2026-12-12)

- 서보 ID: 다리 1~18, 팔 19(좌우) · 21 · 22(위아래) · 23(손목) · 24(그리퍼). **25번은 버스에 없다.**
  눈금은 0~1000 (240°, 1칸 0.24°). 위치는 절대값이라 껐다 켜도 같은 자세면 같은 숫자.
- 카메라 위아래 부호 (`cam_track2.py --mode check`): 21번 **-1**, 22번 **-1** (둘 다 +칸이 카메라를 위로 든다).
- 21번은 쉴 때 약 155. `run_full2/3.sh` 의 `H21=92` 로 시작 각도를 보낸다. 토크가 없으면 위가 무거워 끝까지 처진다.
- 레이저: 24번을 **33 또는 34** 로 보내면 버튼을 눌러 켜진다 (실제로는 약 36에서 버튼에 막혀 멈춤). 34 = 닿기만 하는 자리.
  더 작게 누르면 부러질 수 있다. 끄기는 **60**. 토크를 풀면 그리퍼가 34 근처로 기대지만 힘이 없어 켜지지는 않는다.
- 보행은 Hiwonder 기본 걸음이 아니라 `deploy_safe.py --exp 3p` (RL 정책 `policy_3p.npz`). 접근·보정 코드는 `/aruco_stop/cmd` 로 속도만 보낸다.

## 오늘 고친 것 · 알게 된 것

- **서보 서비스가 안 뜨던 원인**: `/ros_robot_controller/bus_servo/get_state` 에 전압을 물으면(`temp_watch.py`) 노드가
  `bus_servo_read_voltage` 를 불러 AttributeError 로 죽었다. SDK 이름은 `bus_servo_read_vin`, `bus_servo_read_torque_state`.
  `patches/` 대로 2줄 고침. 원본 `ros_robot_controller_node.py.bak_voltage`.
- **button_scan**: 부팅 때 `button_scan.service` (`~/wifi_manager/button_scan.py`) 가 `/dev/rrc` 를 잡는다.
  `unload.py` 가 거부하므로 `--force` 를 쓰거나 `sudo systemctl stop button_scan` (재부팅하면 다시 켜짐). 서보 통신이 섞일 수 있다 (걷기 기록에 서보 빈 값 35번, 루프 83 ms).
- **`unload.py --off`** 는 y/n 을 묻는다. 스크립트에서는 꼭 `--yes`. 안 붙이면 멈춘 채 토크가 계속 걸린다 (이걸로 47°C 까지 올라감).
- **카메라** launch 는 `zsh -ic "ros2 launch peripherals depth_camera.launch.py"` 로 (bash 에서는 `need_compile` 없음 오류). `walk.sh setup` 이 카메라도 끈다.
- `pkill -f 패턴` 을 ssh 한 줄에 쓸 때, 같은 줄에 그 패턴 글자가 있으면 ssh 셸이 자기 자신을 죽인다 (exit 255). 정리 명령은 `relax_legs.sh` 처럼 파일로.
- 배터리: 완충 12.1 V. 서 있기만 해도 11.6 → 11.3 V 까지 처진다. `deploy_safe` 는 시작 10.8 V, 걷는 중 10.3 V 아래면 앉는다.

## 아직 안 된 것

- **걷기 성공 못 함.** 코스 맨 앞(파이프 앞)에서 `run_full3.sh` 를 돌렸는데, 접근 코드가 큰 태그를 찾는 동안 보행 코드가
  '서 있기 20 s 넘음' 으로 먼저 앉았다. 다음: `run_full3.sh` 의 `--max_idle_s 20` 을 40 으로, `button_scan` 끄고 다시.
  파이프 · 계단을 3p 정책이 넘는지는 아직 모름 (README 원래 권장 시작점은 계단 끝, 판까지 50~60 cm).
- teach (`align_marker.py --mode teach`) 는 안 했다. 남아 있는 `align_target.json` 은 오래된 값이라 `run_full3.sh` 는 `--center` 로 대신한다.
- 레이저 직선 긋기 코드 없음. 계획: 위치 보정 후 선 채로 레이저 켜고 19번(좌우)을 돌리면서, 레이저가 아래를 향해 선이 휘지 않게
  21 · 22번을 같이 보정해 용접선 위에 점을 유지. 판 각도는 카메라(큰 태그)로 확인. 손목(23번)으로 레이저 방향을 맞춤.

## 안전

- 다리 토크를 켠 채 오래 세워 두지 말 것 (서보 2개가 탐). 끝나면 바로 `relax_legs.sh`.
- 온도는 `temp_watch.py` 로 보고 50°C 넘으면 중단. 팔 21번도 토크로 버티면 데워진다 (38°C 확인).
- 레이저 쪽에 사람 눈이 없게.

## 로봇에서 가져온 파일 (2026-12-17)

걷기부터 긋기까지(`laser/weld_full.sh`) 돌리는 데 필요한데 로봇에만 있던 것. 로봇에서 쓰던 그대로 복사했다.

| 파일 | 로봇 위치 | 하는 일 |
|---|---|---|
| `aruco_stop/big_marker_lead.py` | `~/aruco_stop/` | 태그 찾기, 영상 변환 (보정·긋기·기록 코드가 가져다 씀) |
| `aruco_stop/cam_home2.py` | `~/aruco_stop/` | 카메라 시작 자세 (21·22번) |
| `aruco_stop/temp_watch.py` | `~/aruco_stop/` | 온도·전압 보기 |
| `aruco_stop/align_target.json` | `~/aruco_stop/` | teach 로 저장한 보정 목표 |
| `rl3p/deploy_safe.py`, `deploy.py`, `rl_core.py`, `walk_key.py`, `walk.sh` | `~/rl3p/` | 강화학습 보행, 서보 노드 켜기 (`walk.sh setup`) |
| `rl3p/policy_3*.npz` | `~/rl3p/` | 보행 정책 (`weld_full.sh` 는 3r) |
| `unload.py` | `~/` | 서보 토크 풀기/걸기, 상태 점검 |
| `laser/laser_pose.json`, `laser_ray.json` | `~/laser/` | 레이저 자세, 레이저 방향 보정값 (이 로봇에서 잰 값. 다른 로봇이면 `laser_calib.py` 로 다시) |

`walk.sh` 가 부르는 `~/.stop_ros.sh` 와 `~/ros2_ws` (Hiwonder 기본 프로그램), 모은 데이터(`~/laser/dataset`)는 여기 없다.
