# ROSpider 용접 데모

Hiwonder ROSpider 팔 끝(집게 대신 용접봉)으로 회색 판 위 **노란 테이프 두 개를 왼쪽 → 오른쪽 직선으로 잇는** 룰베이스 데모.
실행할 때마다 카메라 영상 + 서보 상태 + 명령을 데이터셋으로 저장해, 나중에 이걸로 정책(VLA 등)을 학습시킨다.

실측값과 하드웨어에서 알게 된 사실은 [FINDINGS.md](FINDINGS.md).

## 파일

| 파일 | 역할 |
|---|---|
| `rospider_arm.py` | 팔 기구학(FK/IK), 직선 경로 계획, 서보 인터페이스 |
| `vision.py` | 노란 테이프 탐지, 깊이 → 3D 점, 카메라↔팔 변환 계산 |
| `auto_weld.py` | 카메라로 A/B 자동 탐지 → 직선 용접 → 에피소드 저장 |
| `weld_line.py` | 손으로 팔을 움직여 A/B 찍기, 용접봉 길이 보정(`--calibrate`) |

## 로봇에 올리기 (노트북에서)

```bash
scp -q rospider_arm.py vision.py auto_weld.py weld_line.py ubuntu@192.168.55.1:~/weld/
```

## 사용 순서 (로봇에서)

1. 배터리 충전 확인. `source ~/ros2_ws/.zshrc`, 카메라 노드 실행 중인지 확인.
2. (용접봉을 바꿨을 때만) 길이 보정: `python3 ~/weld/weld_line.py --calibrate` → 나온 값을 `rospider_arm.py` 의 `TOOL` 에.
3. (카메라를 달거나 옮겼을 때만) 카메라 보정: `cd ~/weld && python3 auto_weld.py calib-cam`
   - 팔을 카메라를 가리지 않는 대기 자세에 두고 시작.
   - 작은 노란 테이프 한 조각을 판 위 여러 곳(4~6곳, 넓게, 가능하면 높이도 다르게)에 옮겨 가며: 카메라 탐지 → 팔 힘 풀림 → 용접봉 끝을 테이프 중앙에 대고 Enter.
   - `~/weld/cam_extrinsic.json` 에 저장. 평균 오차 3 mm 이하면 좋음.
4. 자동 용접 + 데이터 수집: `cd ~/weld && python3 auto_weld.py`
   - Enter → 테이프 탐지(탐지 화면 `/tmp/auto_weld_detect.jpg`) → 경로 확인 → Enter 로 실행.
   - 끝나면 성공 여부 y/n 입력 → `~/weld/dataset/ep_날짜_시간/` 에 저장.
   - 로봇/판 위치와 각도를 바꿔 가며 반복.

주요 옵션: `--speed 0.01`(m/s), `--tilt 160`(선호 용접봉 각도, 180=수직 아래), `--hover 0.003`(테이프 위 높이), `--lift 0.03`, `--rate 10`(기록 Hz).

## 데이터셋 형식

```
ep_YYYYmmdd_HHMMSS/
  detect.jpg          탐지 결과(A/B 표시)
  rgb/000000.jpg      컬러 프레임
  depth/000000.png    깊이(uint16, mm)
  steps.jsonl         한 줄 = {t, frame, phase(approach/weld/retract), state[19..22], action[19..22]}
  meta.json           A/B(팔 좌표), 테이프 픽셀/카메라 좌표, 카메라 K, 변환 R/t, 계획 경로, 성공 여부
```

`state` 는 측정 펄스, `action` 은 그 순간 마지막으로 보낸 목표 펄스. 나중에 LeRobot 형식 등으로 변환해 학습.

## 아직 확인 안 된 것

- 카메라 토픽 이름, 깊이 정합 여부, 카메라 장착 위치(몸통 고정 가정) — 로봇에서 첫 실행 때 확인.
- 판 높이가 팔이 닿는 범위인지(FINDINGS.md 의 도달 범위 참고).
- 노란색 HSV 범위(`vision.py` 의 `YELLOW_LO/HI`)는 조명에 따라 조정 필요할 수 있음.
