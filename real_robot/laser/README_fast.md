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
