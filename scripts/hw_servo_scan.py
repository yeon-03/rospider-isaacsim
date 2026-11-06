#!/usr/bin/env python3
# 실물 ROSpider 서보 점검 (읽기만 함. 움직이거나 ID를 바꾸지 않음)
# 로봇(Jetson)에서 실행. 시스템 python3 사용, Isaac Sim 환경 아님.
#   ~/ros2_ws/src/driver/ros_robot_controller/ros_robot_controller 안의 ros_robot_controller_sdk.py 를 씀
#   ROS 노드(ros_robot_controller)가 /dev/rrc 를 잡고 있으면 먼저 꺼야 함
# 사용: python3 hw_servo_scan.py [--sdk 경로] [--dev /dev/rrc]
# 주의: 실기에서 아직 안 돌려 봄 (2026-11-06 작성)
import argparse, os, queue, struct, sys, time

# Hiwonder/ROSpider src/driver/servo_controller/config/servo_controller.yaml 기준
EXPECTED = {
    1: "tibla_LF", 3: "femur_LF", 5: "coxa_LF",
    7: "tibla_LM", 9: "femur_LM", 11: "coxa_LM",
    13: "tibla_LR", 15: "femur_LR", 17: "coxa_LR",
    2: "tibla_RF", 4: "femur_RF", 6: "coxa_RF",
    8: "tibla_RM", 10: "femur_RM", 12: "coxa_RM",
    14: "tibla_RR", 16: "femur_RR", 18: "coxa_RR",
    19: "joint1", 20: "joint2", 21: "joint3", 22: "joint4", 23: "joint5",
    24: "r_joint(그리퍼)",
}

ap = argparse.ArgumentParser()
ap.add_argument("--sdk", default=os.path.expanduser(
    "~/ros2_ws/src/driver/ros_robot_controller/ros_robot_controller"))
ap.add_argument("--dev", default="/dev/rrc")
ap.add_argument("--timeout", type=float, default=0.1)
ap.add_argument("--max_id", type=int, default=30, help="기대 목록 밖 ID도 이 번호까지 찾아봄")
a = ap.parse_args()

sys.path.insert(0, a.sdk)
from ros_robot_controller_sdk import Board, PacketFunction  # noqa: E402


def read(sid, cmd, fmt):
    # SDK의 bus_servo_read_*는 응답이 없으면 락을 쥔 채 무한 대기라서 직접 timeout을 걸어 읽음
    while not board.bus_servo_queue.empty():
        board.bus_servo_queue.get_nowait()
    board.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, [cmd, sid])
    try:
        data = board.bus_servo_queue.get(timeout=a.timeout)
    except queue.Empty:
        return None
    _, _, ok, *info = struct.unpack(fmt, data)
    return info[0] if ok == 0 and info else None


board = Board(device=a.dev)
board.enable_reception()
time.sleep(0.2)

# 버스에 하나만 꽂혀 있으면 254(브로드캐스트)로 그 서보의 ID를 바로 읽을 수 있음
print("브로드캐스트 ID 읽기(서보 1개만 연결했을 때만 의미 있음):", read(254, 0x12, "<BBbB"))

found = {}
for sid in range(1, a.max_id + 1):
    if read(sid, 0x12, "<BBbB") is not None:
        found[sid] = dict(
            pos=read(sid, 0x05, "<BBbh"),
            vin=read(sid, 0x07, "<BBbH"),
            temp=read(sid, 0x09, "<BBbB"),
            offset=read(sid, 0x22, "<BBbb"),
        )

print(f"\n{'ID':>3} {'관절':<16} {'상태':<6} 위치(0~1000)  전압(mV)  온도(C)  오프셋")
for sid in sorted(set(EXPECTED) | set(found)):
    name = EXPECTED.get(sid, "(목록에 없음)")
    if sid in found:
        f = found[sid]
        print(f"{sid:>3} {name:<16} {'OK':<6} {str(f['pos']):>12} {str(f['vin']):>9} "
              f"{str(f['temp']):>8} {str(f['offset']):>7}")
    else:
        print(f"{sid:>3} {name:<16} 응답없음")

missing = [s for s in EXPECTED if s not in found]
extra = [s for s in found if s not in EXPECTED]
print(f"\n응답 {len(found)}개 / 기대 {len(EXPECTED)}개")
if missing: print("응답 없는 ID:", missing)
if extra: print("목록에 없는 ID (ID가 잘못 설정된 서보일 수 있음):", extra)
