#!/usr/bin/env python3
"""relax_legs_topic.py - 서보 노드를 끄지 않고 다리(1~18) 토크를 ROS 토픽으로 푼다.

relax_legs.sh 와 차이:
  relax_legs.sh 는 unload.py 가 /dev/rrc 를 직접 열어서 서보 노드를 껐다 켠다 (walk.sh setup -> stop_ros 가 카메라도 끔).
  이건 /ros_robot_controller/bus_servo/set_state (enable_torque=[1,1] = 이 보드에서 '풀기', temp_guard.py 와 같음) 로 보내서
  서보 노드·카메라·온도 감시를 그대로 둔다.

안전 순서:
  1) 서보 노드(get_state 서비스)가 살아 있는지 확인. 없으면 종료 코드 2 -> weld_fast.sh 가 기존 relax_legs.sh 로 진행
  2) 다리에 위치 명령을 보내는 프로그램(deploy_safe 등)이 끝났는지 확인.
     위치 명령을 받으면 토크가 다시 걸리고, 선 채로 풀면 주저앉기 때문.
     프로세스가 남아 있으면 --wait_s 동안 기다림 (deploy_safe 는 끝날 때 천천히 앉음).
     그래도 남아 있으면 SIGINT 를 보내 '천천히 앉고 끝나기'를 요청하고 더 기다림. 그래도 남으면 종료 코드 4 (안 풂)
     set_position 토픽에 우리 말고 발행자가 있어도 같은 방식으로 기다림.
  3) 온도 감시(temp_guard)는 끄지 않고 잠깐 멈춤(SIGSTOP) -> 다 보낸 뒤 다시 켬(SIGCONT). 재시작 sleep 5 가 없어짐
  4) 서보마다 --gap 간격으로 --repeat 번 보냄 (한꺼번에 보내면 버스 응답 누락, 2026-12-13)

확인: 토크 상태 읽기는 서보 노드를 죽인다 (weld_demo/rospider_arm.py 주석). 그래서 소프트웨어로 '풀렸는지'는 확인 안 함.
     처음에는 박스 위에서 손으로 확인할 것:
       python3 ~/laser/relax_legs_topic.py --ids 5            # 다리 서보 하나만
       python3 ~/laser/relax_legs_topic.py --dry              # 보내지 않고 점검만

종료 코드: 0 보냄 / 2 서보 노드 없음 / 4 다리 명령 프로그램이 안 끝남 (안 풂)
"""
import argparse, os, signal, subprocess, sys, time

LEG_CMD_PROCS = ["deploy_safe", "deploy.py", "track_to_plate", "align_marker", "cam_track",
                 "hold_legs", "sit_legs", "walk_key", "stand_line"]
POS_TOPIC = "/ros_robot_controller/bus_servo/set_position"

ap = argparse.ArgumentParser()
ap.add_argument("--ids", default=",".join(str(i) for i in range(1, 19)))
ap.add_argument("--gap", type=float, default=0.05, help="서보 사이 간격 [s]")
ap.add_argument("--repeat", type=int, default=2, help="서보마다 보내는 횟수")
ap.add_argument("--wait_s", type=float, default=15.0, help="다리 명령 프로그램이 끝나길 기다리는 시간 [s]")
ap.add_argument("--sit_wait_s", type=float, default=12.0, help="SIGINT 뒤 천천히 앉고 끝나길 기다리는 시간 [s]")
ap.add_argument("--dry", action="store_true", help="점검만 하고 안 보냄")
a = ap.parse_args()
ids = [int(x) for x in a.ids.split(",") if x]
T0 = time.monotonic()


def say(s):
    print(f"[relax {time.monotonic() - T0:4.1f}s] {s}", flush=True)


def pids_of(pat):
    r = subprocess.run(["pgrep", "-f", pat], capture_output=True, text=True)
    me = {os.getpid(), os.getppid()}
    return [int(p) for p in r.stdout.split() if int(p) not in me]


def leg_cmd_pids():
    out = {}
    for p in LEG_CMD_PROCS:
        for pid in pids_of(p):
            if pid not in out:
                try:
                    cmd = open(f"/proc/{pid}/cmdline").read().replace("\0", " ").strip()
                except OSError:
                    continue
                if "relax_legs_topic" in cmd or not cmd.startswith(("python", "/usr/bin/python")):
                    continue
                out[pid] = cmd[:80]
    return out


import rclpy
from ros_robot_controller_msgs.msg import SetBusServoState, BusServoState
from ros_robot_controller_msgs.srv import GetBusServoState

rclpy.init(); n = rclpy.create_node("relax_legs_topic")
cli = n.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
pub = n.create_publisher(SetBusServoState, "/ros_robot_controller/bus_servo/set_state", 10)
if not cli.wait_for_service(timeout_sec=3):
    say("서보 노드 없음 -> 기존 방식(relax_legs.sh)으로"); sys.exit(2)


def pos_publishers():
    rclpy.spin_once(n, timeout_sec=0.05)
    return [f"{i.node_name}" for i in n.get_publishers_info_by_topic(POS_TOPIC) if i.node_name != "hold20"]  # hold20: 20번 고정 (팔), 다리 아님


def wait_clear(secs):
    t = time.monotonic()
    while time.monotonic() - t < secs:
        if not leg_cmd_pids() and not pos_publishers():
            return True
        time.sleep(0.3)
    return not leg_cmd_pids() and not pos_publishers()


# 2) 다리 명령 프로그램이 끝났는지
time.sleep(0.5)   # 발행자 정보가 퍼질 시간
if not wait_clear(a.wait_s):
    left = leg_cmd_pids()
    say(f"아직 돌고 있음: {list(left.values()) or pos_publishers()} -> 천천히 앉고 끝내기 요청 (SIGINT)")
    for pid in left:
        try:
            os.kill(pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    if not wait_clear(a.sit_wait_s):
        say(f"[중단] 안 끝남: {list(leg_cmd_pids().values())} 발행자 {pos_publishers()} -> 토크 안 풂")
        sys.exit(4)
say("다리 명령 프로그램 없음 (앉기 끝)")

if a.dry:
    say(f"[dry] 보낼 대상 {ids}, 서보 노드 OK -> 안 보냄"); sys.exit(0)

# 3) 온도 감시 잠깐 멈춤
guards = pids_of("temp_guard.py")


def resume(*_):
    for pid in guards:
        try:
            os.kill(pid, signal.SIGCONT)
        except ProcessLookupError:
            pass


for pid in guards:
    try:
        os.kill(pid, signal.SIGSTOP)
    except ProcessLookupError:
        pass
signal.signal(signal.SIGTERM, lambda *_: (resume(), sys.exit(1)))

# 4) 하나씩 풀기
try:
    for r in range(a.repeat):
        for i in ids:
            m = SetBusServoState(); m.state = [BusServoState(present_id=[1, i], enable_torque=[1, 1])]
            pub.publish(m); time.sleep(a.gap)
    time.sleep(0.2)
finally:
    resume()
say(f"다리 {len(ids)}개 토크 풀기 보냄 ({a.repeat}회), 온도 감시 {len(guards)}개 다시 켬")
n.destroy_node(); rclpy.shutdown()
