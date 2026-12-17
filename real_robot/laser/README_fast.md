# weld_fast: 보행 끝 → 레이저 긋기 전환 단축 (2026-12-17, 강연경)

기존 `weld_full.sh`, `relax_legs.sh`, `rec_episode.py` 는 그대로 두고 새 파일만 추가함.

| 파일 | 하는 일 |
|---|---|
| `weld_fast.sh` | weld_full.sh 와 같은 흐름. 단계마다 시각을 `~/run_logs/weld_fast_times.log` 에 기록 |
| `relax_legs_topic.py` | 서보 노드를 끄지 않고 set_state 토픽으로 다리 1~18 토크 풂 → 카메라·온도 감시 유지 |
| `rec_episode_wait.py` | 미리 켜 두고 `/tmp/rec_go` 가 생기면 기록 시작 (대기 프레임은 안 들어감) |

## 안전 장치
- 다리에 위치 명령을 보내는 프로그램(deploy_safe 등)이 끝난 뒤에만 풂. 위치 명령이 오면 토크가 다시 걸리고, 선 채로 풀면 주저앉음
- 안 끝나 있으면 기다리고 → SIGINT(천천히 앉고 끝내기) → 그래도 안 끝나면 **안 풀고 중단** (코드 4)
- 서보 노드가 없으면 기존 relax_legs.sh 로 자동 진행 (코드 2)
- 온도 감시는 끄지 않고 보내는 동안만 멈춤(SIGSTOP/SIGCONT)
- 토크 상태 읽기는 서보 노드를 죽이므로 안 함 → 처음엔 손으로 확인

## 처음 시험 순서 (모터 보호)
1. 박스 위: `python3 ~/laser/relax_legs_topic.py --dry` (점검만)
2. 박스 위: `python3 ~/laser/relax_legs_topic.py --ids 5` → 5번 다리가 손으로 움직이는지 확인
3. 박스 위: 전체 `python3 ~/laser/relax_legs_topic.py`
4. 바닥: `bash ~/laser/weld_fast.sh` 3회, `weld_fast_times.log` 로 시간 비교 (목표: 앉음 → 긋기 시작 10초 이하)

## 데이터 자동 수집: collect_loop.sh (앉은 채 긋기만 반복)
로봇은 뒤로 못 걸어서 걷기까지 자동 반복은 안 됨 → 판 앞에 붙고 앉은 상태에서 **긋기만** 반복 (다리 안 씀).
```
REC=1 SKIP_TRACK=1 bash ~/laser/weld_fast.sh     # 1회: 붙고 앉고 긋기 (사람이 y/n)
bash ~/laser/collect_loop.sh 10                   # 그 자리에서 10회 자동
```
- 회차마다 팔을 '위치 보정 직후 자세'(실측 범위 안에서 조금씩)로 보낸 뒤 기록 → 실제 순서(보정 → 긋기)와 같은 시작
- 주 데이터는 매번 보정까지 하는 `REC=1 weld_fast.sh`. 이건 보조용 (보정 오차 한 점에서 반복)
- 팔 서보 최고 온도가 ARM_COOL(42°C) 아래일 때만 다음 회차. 배터리 11.0V 아래, 3번 연속 실패면 멈춤
- success 는 자동 판정(tag_line 이 끝까지 갔는지). 선이 실제로 맞았는지는 나중에 사람이 확인
- 10회쯤마다 로봇 위치를 바꿔서(weld_fast.sh RAND=1) 태그 위치도 다양하게
