#!/bin/bash
# 로봇(Jetson)에서 직접 정책 걷기를 돌리는 도우미. 로봇의 ~/rl3p 에 deploy.py, rl_core.py, policy_3p.npz 와 같이 둔다.
#
#   ./walk.sh setup            처음 한 번: 자동 실행 프로그램 끄고 서보 노드만 켬 (로봇 안 움직임)
#   ./walk.sh dry  [초]         서보에 안 보내고 정책만 계산 (로봇 안 움직임)
#   ./walk.sh stand            ⚠️ 정책 기본자세로 서기만 (3p · 3m 은 몸 12 cm 로 일어섬, 3q 는 실물 시작 자세 그대로)
#   ./walk.sh walk [초] [속도]  ⚠️ 일어선 뒤 걷기 (기본 5초, 0.15 m/s). 끝나면 원래 자세로
#   ./walk.sh air  [초] [속도]  ⚠️ walk 와 같은데 기울기 멈춤을 끔 (손으로 들고 공중에서 볼 때)
#   ./walk.sh stop             걷기 즉시 중단 (로봇은 마지막 자세에서 멈춤)
#   옆걸음 (EXP=3r, 3s): 네 번째 값이 옆 속도 (+ 왼쪽). 예) EXP=3s ./walk.sh air 5 0 0.1  = 제자리에서 왼쪽으로
#   3s = 3r + 제자리 돌기 더 잘 됨 (지금 추천)
#
# 걷기는 로봇 안에서 따로 돌아서, 노트북 연결(USB · 와이파이 · ssh)이 끊겨도 정한 시간만 걷고 멈춘다.
# 화면 출력은 ~/rl3p/logs/last.txt 에도 남는다. 원래 상태(앱, 음성 등)로 되돌리려면 로봇을 재부팅.
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash >/dev/null 2>&1
source "$HOME/ros2_ws/install/setup.bash" >/dev/null 2>&1
export ROS_DOMAIN_ID=10
mkdir -p logs
SECS="${2:-5}"; VX="${3:-0.15}"; VY="${4:-0}"; EXP="${EXP:-3p}"   # 다른 정책: EXP=3s ./walk.sh walk 5 (3s · 3r · 3q · 3m · 3p)

run_bg() {   # 연결이 끊겨도 계속 돌게 따로 띄우고, 화면에는 기록을 따라 보여 준다
  setsid nohup python3 -u deploy.py "$@" > logs/last.txt 2>&1 < /dev/null &
  local pid=$!
  tail --pid=$pid -n +1 -f logs/last.txt
}

case "$1" in
  setup)
    bash ~/.stop_ros.sh >/dev/null 2>&1; sleep 2
    setsid nohup ros2 launch ros_robot_controller ros_robot_controller.launch.py > /tmp/rrc.log 2>&1 < /dev/null &
    sleep 6
    if grep -q start /tmp/rrc.log; then echo "준비 끝 (서보 노드 켜짐)"; else echo "서보 노드가 안 켜졌다: /tmp/rrc.log 확인"; fi ;;
  dry)   run_bg --exp "$EXP" --mode dry --secs "$SECS" --vx "$VX" --vy "$VY" ;;
  stand) echo "3초 뒤 일어섬"; sleep 3; run_bg --exp "$EXP" --mode stand ;;
  walk)  echo "3초 뒤 시작: ${SECS}초, ${VX} m/s"; sleep 3; run_bg --exp "$EXP" --mode run --secs "$SECS" --vx "$VX" --vy "$VY" ;;
  air)   echo "3초 뒤 시작 (공중, 기울기 멈춤 꺼짐): ${SECS}초, ${VX} m/s"; sleep 3; run_bg --exp "$EXP" --mode run --secs "$SECS" --vx "$VX" --vy "$VY" --tilt_kill 90 ;;
  stop)  pkill -f "python3 -u deploy.py" && echo "중단함" || echo "돌고 있는 걷기 없음" ;;
  *)     sed -n "2,13p" "$0" ;;
esac
