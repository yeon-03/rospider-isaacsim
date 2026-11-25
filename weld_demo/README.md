# ROSpider 용접 데모

Hiwonder ROSpider 팔 끝(집게 대신 용접봉)으로 회색 판 위 **노란 테이프 두 개를 왼쪽 → 오른쪽 직선으로 잇는** 룰베이스 데모.
판과 벽처럼 두 면이 만나는 모서리(필렛 용접 자리)가 보이면, 두 면을 평면으로 맞춰 그 교선을 용접선으로 쓰고 테이프는 시작/끝 표시로만 쓴다.
용접봉은 모서리를 이등분하는 방향(두 면 사이 45° 쪽)으로 기울인다. 면이 하나뿐이면 테이프 아래 평면 기준으로 간다.
실행할 때마다 카메라 영상 + 서보 상태 + 명령을 데이터셋으로 저장해, 나중에 이걸로 정책(VLA 등)을 학습시킨다.

실측값과 하드웨어에서 알게 된 사실은 [FINDINGS.md](FINDINGS.md).

## 파일

| 파일 | 역할 |
|---|---|
| `rospider_arm.py` | 팔 기구학(FK/IK), 직선 경로 계획, 서보 인터페이스 |
| `vision.py` | 노란 테이프 탐지, 판 평면(RANSAC) + 시선 교점으로 테이프 3D 위치, 두 평면 교선(용접선), 카메라↔팔 변환 계산 |
| `auto_weld.py` | 카메라로 A/B 자동 탐지 → 직선 용접 → 에피소드 저장 |
| `stand.py` | 받침대 STL 생성기(기본 자세 높이 72 mm, 모서리 둥글게). `rospider_stand.stl` 이 결과물 |
| `chair_stand.py` | ㄴ자 용접판(605 x 123, 벽 202 mm) 받침대 STL 생성기. 비계 클램프 느낌의 파이프 의자: 직관(세워 출력) + 피팅(엘보/티/크로스/바닥 플랜지/캡, 육각 볼트 돌기, M4 고정 구멍) + 앞 턱 클립 6개(판 앞 미끄럼 방지). 판 바닥 130 mm, 유격 3 mm. 결과물 `chair_stand/` (부품 목록은 실행 출력) |
| `weld_line.py` | 손으로 팔을 움직여 A/B 찍기, 용접봉 길이 보정(`--calibrate`) |

## 로봇에 올리기 (노트북에서)

```bash
scp -q rospider_arm.py vision.py auto_weld.py weld_line.py ubuntu@192.168.55.1:~/weld/
```

## 사용 순서 (로봇에서)

1. 배터리 충전 확인. `source ~/ros2_ws/.zshrc`, 카메라 노드 실행 중인지 확인.
   - `auto_weld.py` 가 돌아가는 동안 실시간 화면(컬러 | 깊이, 테이프 빨간 윤곽, 용접선 보라색)을 `http://192.168.55.1:8080/stream?topic=/weld/view` 에서 볼 수 있다. 시작할 때 주소가 출력된다.
2. (용접봉을 바꿨을 때만) 길이 보정: `python3 ~/weld/weld_line.py --calibrate` → 나온 값을 `rospider_arm.py` 의 `TOOL` 에.
3. (카메라를 달거나 옮겼을 때만) 카메라 보정: `cd ~/weld && python3 auto_weld.py calib-cam`
   - 카메라는 팔 끝(link4)에 달려 있다. 먼저 팔 힘이 풀리면 손으로 팔을 잡아 팔을 위로 들어 카메라가 판을 20~30 cm 떨어져 비스듬히 내려다보게 둔다(용접 자세와는 별개) → 이 "보기 자세"가 저장되고, 탐지는 항상 이 자세에서 한다.
   - A, B 테이프는 그대로 두고 2~4개를 더 붙여(모두 4~6개, 불규칙하게) 한 번에 탐지 → 팔 힘 풀림 → 용접봉 끝을 각 테이프 한가운데에 **아무 순서로** 대고 Enter. 어느 터치가 어느 테이프인지는 스크립트가 맞춘다. 끝나면 추가 테이프는 뗀다.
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

- 판 높이가 팔이 닿는 범위인지(FINDINGS.md 의 도달 범위 참고).
- 노란색 HSV 범위(`vision.py` 의 `YELLOW_LO/HI`)는 조명에 따라 조정 필요할 수 있음.
