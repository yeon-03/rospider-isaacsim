#!/usr/bin/env python3
"""ROSpider 버스 서보 토크 해제 / 상태 점검.

왜 필요한가 — ROSpider 는 부팅하면서 start_app_node.service 가
bringup.launch.py 를 띄우고, 그 안의 ros_robot_controller 노드가 서보를 잡는다.
그대로 두면 18 개가 계속 전류를 먹으며 자세를 버틴다. 움직이지 않아도 뜨겁다.

  python3 unload.py --scan     상태 점검 (전압·온도·토크) — 로봇 안 건드림
  python3 unload.py --off      토크 풀기
  python3 unload.py --on       토크 걸기
  python3 unload.py --temp-limit 70   과열 보호 임계값 설정

⚠️ 토크를 풀면 로봇은 그 자리에서 주저앉는다. 받침대에 올리고 할 것.

⚠️ /dev/rrc 는 ros_robot_controller 노드가 쥐고 있다. 같은 시리얼 포트에
   둘이 쓰면 패킷이 섞인다. 그래서 점유 중이면 **기본적으로 거부**한다.
   먼저 멈출 것:   sudo systemctl stop start_app_node
   다시 켤 때:     sudo systemctl start start_app_node

API 는 젯슨의 ros_robot_controller_sdk.py 에서 직접 확인한 것이다 (2026-12-04):
   bus_servo_enable_torque(servo_id, enable)   enable=True 면 0x0B, False 면 0x0C
      ⚠️ 그런데 이 보드는 **이름과 반대로** 동작한다 (2026-12-04 실물 확인):
         0x0B = 푼다(unload),  0x0C = 건다(load)
      그래서 여기서는 enable 인자를 항상 뒤집어서 넘긴다. set_torque() 참고.
   bus_servo_read_vin(servo_id) / read_temp / read_torque_state
   bus_servo_set_temp_limit(servo_id, limit)
"""
import argparse
import os
import shutil
import subprocess
import sys
import time

SERVO_IDS = list(range(1, 25))   # 다리 1~18 + 팔/목 19~24
SDK_PATH = ("/home/ubuntu/ros2_ws/src/driver/ros_robot_controller/"
            "ros_robot_controller")

# 관절 이름 — 어느 서보가 어느 다리인지 바로 보이게
JOINT = {1: "tibla_LF", 2: "tibla_RF", 3: "femur_LF", 4: "femur_RF",
         5: "coxa_LF", 6: "coxa_RF", 7: "tibla_LM", 8: "tibla_RM",
         9: "femur_LM", 10: "femur_RM", 11: "coxa_LM", 12: "coxa_RM",
         13: "tibla_LR", 14: "tibla_RR", 15: "femur_LR", 16: "femur_RR",
         17: "coxa_LR", 18: "coxa_RR",
         # 팔·목 (ros2_ws kinematics_control.py 에서 확인, 2026-12-04)
         19: "팔 joint1", 20: "팔 joint2", 21: "팔 joint3",
         22: "팔 joint4", 23: "목 joint5", 24: "그리퍼"}

LEG_IDS = list(range(1, 19))     # 다리만
ARM_IDS = list(range(19, 25))    # 팔·목


def port_holder(device):
    """그 포트를 쥔 프로세스. 없으면 빈 문자열."""
    if not os.path.exists(device):
        return ""
    if not shutil.which("fuser"):
        return ""
    try:
        r = subprocess.run(["fuser", "-v", device], capture_output=True,
                           text=True, timeout=5)
        for s in (r.stdout, r.stderr):
            s = s.strip()
            if s and any(t.isdigit() for t in s.replace("\n", " ").split()):
                return s
    except Exception:
        pass
    return ""


def holder_services(held_text):
    """점유 중인 PID 들이 어느 서비스 소속인지 알아내 멈출 대상을 고른다.

    예전에는 무조건 start_app_node 를 멈추라고 했는데, 실제로 잡고 있는 게
    button_scan 일 때가 있어 엉뚱한 안내가 나갔다. PID 를 직접 본다.
    """
    import subprocess
    pids = [t for t in held_text.replace("\n", " ").split() if t.isdigit()]
    svcs = []
    for p in pids:
        try:
            cmd = subprocess.run(["ps", "-o", "cmd=", "-p", p],
                                 capture_output=True, text=True,
                                 timeout=3).stdout.strip()
        except Exception:
            cmd = ""
        if "button_scan" in cmd:
            s = "button_scan"
        elif "ros_robot_controller" in cmd or "bringup" in cmd:
            s = "start_app_node"
        else:
            # 서비스가 아니면 systemctl 로는 못 멈춘다. PID 를 그대로 넘긴다.
            s = "kill:%s:%s" % (p, cmd[:48] or "알 수 없음")
        if s not in svcs:
            svcs.append(s)
    return svcs or ["start_app_node", "button_scan"]


def jetson_power():
    """젯슨 입력 레일 (INA3221 VDD_IN). (전압mV, 전류mA) 또는 None.

    이건 배터리가 아니라 **젯슨에 들어가는 5V 레귤레이터 출력**이다.
    배터리 잔량은 못 보지만, 젯슨이 지금 몇 W 를 먹는지는 여기서 본다.
    """
    import glob
    for h in glob.glob("/sys/class/hwmon/hwmon*"):
        try:
            if "ina3221" not in open(os.path.join(h, "name")).read().strip():
                continue
        except Exception:
            continue
        for n in (1, 2, 3):
            try:
                lab = open(os.path.join(h, "in%d_label" % n)).read().strip()
                if lab != "VDD_IN":
                    continue
                v = int(open(os.path.join(h, "in%d_input" % n)).read())
                c = int(open(os.path.join(h, "curr%d_input" % n)).read())
                return v, c
            except Exception:
                continue
    return None


def board_battery(board, wait_s=2.0):
    """보드가 올려주는 배터리 전압 [mV]. 없으면 None.

    ⚠️ get_battery() 는 큐에서 꺼내는 방식이라 **한 번 부르면 거의 None 이다.**
       보드가 밀어 올릴 때까지 잠깐 폴링해야 잡힌다 (2026-12-04 확인).
       실측 밀어올리는 주기는 약 1 초다. 0.8 초만 기다리면 절반쯤 놓친다.
    """
    t0, last = time.time(), None
    while time.time() - t0 < wait_s:
        try:
            v = board.get_battery()
        except Exception:
            v = None
        if v is not None:
            last = v
        time.sleep(0.03)
    return last


def power_line(board, cells=3):
    """스캔/감시 아래에 붙일 전원 한 줄. (문자열, 배터리mV)"""
    parts = []
    bv = board_battery(board)
    if bv:
        per = bv / float(cells) / 1000.0
        mark = ""
        if bv < 9900:
            mark = "  ← 위험. 즉시 충전"
        elif bv < 10500:
            mark = "  ← 낮음. 충전 권장"
        parts.append("배터리 %.2f V (%dS 가정, 셀당 %.2f V)%s"
                     % (bv / 1000.0, cells, per, mark))
    else:
        parts.append("배터리 못 읽음")
    j = jetson_power()
    if j:
        v, c = j
        parts.append("젯슨 %.2f V x %.2f A = %.1f W"
                     % (v / 1000.0, c / 1000.0, v * c / 1e6))
    else:
        parts.append("젯슨 전원 못 읽음")
    return "전원  " + "   ".join(parts), bv


def open_board(device):
    try:
        from ros_robot_controller_sdk import Board
    except ImportError:
        sys.path.append(SDK_PATH)
        try:
            from ros_robot_controller_sdk import Board
        except ImportError as e:
            return None, f"SDK 를 못 찾음: {e}"
    try:
        b = Board(device=device)
        b.enable_reception()
        time.sleep(0.2)
        return b, None
    except Exception as e:
        return None, f"Board 를 못 염: {e}"


def _one(v):
    """SDK 의 read_* 는 튜플/리스트로 올 때가 있다. 첫 값만 꺼낸다."""
    if isinstance(v, (list, tuple)):
        return v[0] if v else None
    return v


def append_log(path, rows, tag):
    """측정 한 줄씩 CSV 에 덧붙인다.

    왜 — 서보가 상하는 건 한 번 재서는 안 보이고 **추세로** 보인다.
    ID 6 이 형제들보다 뜨겁다는 것도 두 번 재서 비교했기에 보였다.
    매번 눈으로 기억할 수 없으니 기계가 쌓게 한다.
    """
    import csv
    import datetime
    new = not os.path.exists(path)
    ts = datetime.datetime.now().isoformat(timespec="seconds")
    try:
        with open(path, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["시각", "꼬리표", "ID", "관절", "응답",
                            "전압_mV", "온도_C", "토크상태_원본"])
            for r in rows:
                w.writerow([ts, tag] + r)
        return True, path
    except Exception as e:
        return False, str(e)


def scan(board, ids, log_path=None, tag=""):
    """각 ID 의 응답·전압·온도·토크 상태를 표로. 읽기만 한다."""
    print(f"{'ID':>3} {'관절':<10} {'응답':<6} {'전압[V]':>8} {'온도[°C]':>9} "
          f"{'토크':<6} 비고")
    print("-" * 62)
    rows = []
    dead, hot, odd_v, loaded = [], [], [], []
    for i in ids:
        name = JOINT.get(i, "?")
        vin = tmp = tq = None
        try:
            vin = _one(board.bus_servo_read_vin(i))
            tmp = _one(board.bus_servo_read_temp(i))
            tq = _one(board.bus_servo_read_torque_state(i))
        except Exception:
            pass
        alive = any(x is not None for x in (vin, tmp, tq))
        note = ""
        vs = f"{vin/1000.0:8.2f}" if isinstance(vin, (int, float)) else f"{'-':>8}"
        ts = f"{tmp:9d}" if isinstance(tmp, int) else f"{'-':>9}"
        # 레지스터(0x0D)는 HiWonder 버스 서보 원래 프로토콜 그대로다:
        #    1 = 로드됨(토크 걸림),  0 = 언로드됨(토크 풀림)
        # 뒤집혀 있는 쪽은 레지스터가 아니라 **보드의 0x0B/0x0C 서브명령**이다.
        # 2026-12-04: 한동안 이 표를 거꾸로 적어 두어 '풀림'으로 보이는데 실제로는
        #             걸려 있었다. 사용자가 손으로 만져 보고 잡아냈다.
        qs = {1: "걸림", 0: "풀림"}.get(tq, "-")
        if not alive:
            note = "← 응답 없음"
            dead.append(i)
        else:
            if isinstance(tmp, int) and tmp >= 65:
                note = "← 뜨겁다"
                hot.append(i)
            if isinstance(tmp, int) and tmp >= 80:
                note = "← 위험"
            if isinstance(vin, (int, float)) and not (9000 <= vin <= 12800):
                note += "  ← 전압 이상"
                odd_v.append(i)
            if tq == 1:
                note += "  ← 토크 걸림(발열 중)"
                loaded.append(i)
        print(f"{i:>3} {name:<10} {'O' if alive else 'X':<6} {vs} {ts} {qs:<6} {note}")
        rows.append([i, name, 1 if alive else 0,
                     vin if isinstance(vin, (int, float)) else "",
                     tmp if isinstance(tmp, int) else "",
                     tq if tq is not None else ""])
    print("-" * 62)
    live = [i for i in ids if i not in dead]
    print(f"응답 {len(live)}/{len(ids)}"
          f"  (다리 {len([i for i in live if i <= 18])}/"
          f"{len([i for i in ids if i <= 18])}"
          f", 팔·목 {len([i for i in live if i > 18])}/"
          f"{len([i for i in ids if i > 18])})", end="")
    if dead:
        print(f"   응답없음: {dead} ({[JOINT.get(i,'?') for i in dead]})", end="")
    if hot:
        print(f"   과열: {hot}", end="")
    if odd_v:
        print(f"   전압이상: {odd_v}", end="")
    if loaded:
        print(f"\n⚠️ 토크가 걸린 서보 {len(loaded)} 개: {loaded}", end="")
        print("   →  python3 unload.py --off --yes", end="")
    print()
    pl, _bv = power_line(board)
    print(pl)
    if log_path:
        ok, info = append_log(log_path, rows, tag)
        print(f"기록: {info}" if ok else f"기록 실패: {info}")
    return dead



def read_one(board, i):
    """서보 하나의 전압·온도·토크·위치를 읽는다. 실패하면 None 들."""
    vin = tmp = tq = pos = None
    try:
        vin = _one(board.bus_servo_read_vin(i))
        tmp = _one(board.bus_servo_read_temp(i))
        tq = _one(board.bus_servo_read_torque_state(i))
        pos = _one(board.bus_servo_read_position(i))
    except Exception:
        pass
    return vin, tmp, tq, pos


def watch(board, ids, period, log_path=None, tag="watch"):
    """스캔 표를 그대로 실시간 갱신한다. 화면을 지우고 다시 그린다.

    읽기 한 번에 서보당 약 100 ms 가 걸린다. 24 개면 한 바퀴에 2 초쯤이다.
    더 빠르게 보려면 --ids 로 대상을 줄일 것.
    """
    base_t, prev_p = {}, {}
    base_bv, base_bt = [None], [None]    # 감시 시작 시점의 배터리 전압/시각
    n = 0
    try:
        while True:
            n += 1
            t0 = time.time()
            lines, rows, loaded, dead = [], [], [], []
            for i in ids:
                vin, tmp, tq, pos = read_one(board, i)
                ok = any(x is not None for x in (vin, tmp, tq))
                base_t.setdefault(i, tmp if isinstance(tmp, int) else None)
                dt = (tmp - base_t[i]) if (isinstance(tmp, int)
                                           and isinstance(base_t.get(i), int)) else None
                dp = (pos - prev_p[i]) if (isinstance(pos, int)
                                           and isinstance(prev_p.get(i), int)) else None
                prev_p[i] = pos
                vs = f"{vin/1000.0:7.2f}" if isinstance(vin, (int, float)) else f"{'-':>7}"
                ts = f"{tmp:5d}" if isinstance(tmp, int) else f"{'-':>5}"
                ds = f"{dt:+4d}" if isinstance(dt, int) else f"{'-':>4}"
                qs = {1: "걸림", 0: "풀림"}.get(tq, "-")
                note = ""
                if not ok:
                    note = "응답 없음"
                    dead.append(i)
                else:
                    if tq == 1:
                        note = "◀ 토크 걸림"
                        loaded.append(i)
                    if isinstance(dt, int) and dt >= 2:
                        note += "  가열중"
                    elif isinstance(dt, int) and dt <= -2:
                        note += "  식는중"
                    if isinstance(dp, int) and abs(dp) >= 3:
                        note += "  움직임"
                    if isinstance(tmp, int) and tmp >= 65:
                        note += "  ← 뜨겁다"
                lines.append(f"{i:>3} {JOINT.get(i,'?'):<10} {'O' if ok else 'X':<3}"
                             f"{vs} {ts} {ds} {qs:<5} {note}")
                rows.append([i, JOINT.get(i, "?"), 1 if ok else 0,
                             vin if isinstance(vin, (int, float)) else "",
                             tmp if isinstance(tmp, int) else "",
                             tq if tq is not None else ""])
            dur = time.time() - t0
            out = ["\033[H\033[2J" + "=" * 64,
                   f"ROSpider 실시간 감시   {n}회차   {time.strftime('%H:%M:%S')}"
                   f"   한바퀴 {dur:.1f}초",
                   "=" * 64,
                   f"{'ID':>3} {'관절':<10} {'응':<3}{'전압[V]':>7} {'온도':>5} "
                   f"{'Δ온':>4} {'토크':<5} 비고",
                   "-" * 64] + lines + ["-" * 64]
            out.append(f"응답 {len(ids)-len(dead)}/{len(ids)}"
                       + (f"   응답없음 {dead}" if dead else ""))
            if loaded:
                out.append(f"⚠️ 토크 걸림 {len(loaded)}개: {loaded}  "
                           f"→ 다른 창에서  python3 unload.py --off --yes")
            else:
                out.append("토크: 전부 풀림")
            pl, bv = power_line(board)
            if bv is not None:
                if base_bv[0] is None:
                    base_bv[0], base_bt[0] = bv, time.time()
                dmin = (time.time() - base_bt[0]) / 60.0
                if dmin >= 1.0 and bv < base_bv[0]:
                    rate = (base_bv[0] - bv) / dmin          # mV/분
                    left = (bv - 9900) / rate if rate > 0 else None
                    pl += "   소모 %.0f mV/분" % rate
                    if left is not None and left > 0:
                        pl += " · 9.9 V 까지 약 %.0f분" % left
            out.append(pl)
            out.append(f"Δ온 은 감시 시작 시점 대비. 멈추려면 Ctrl-C "
                       f"(갱신 {period}초)")
            print("\n".join(out), flush=True)
            if log_path:
                append_log(log_path, rows, f"{tag}{n}")
            time.sleep(max(0.0, period - dur))
    except KeyboardInterrupt:
        print("\n감시를 멈췄다.")
    return 0


def alive(board, i):
    """그 ID 가 응답하는지. 읽기만 한다."""
    for _ in range(2):
        try:
            if _one(board.bus_servo_read_vin(i)) is not None:
                return True
        except Exception:
            pass
        time.sleep(0.05)
    return False


def set_id(board, old, new, yes=False):
    """서보 ID 를 바꾼다. 되돌리기 어려우므로 앞뒤로 다 확인한다.

    ⚠️ 254 는 브로드캐스트다. 그걸로 바꾸면 **버스의 모든 서보가 같은 ID**
       가 되어 수습이 어렵다. 그래서 막는다.
    """
    if old == 254 or new == 254:
        print("[거부] 254 는 브로드캐스트다. 전 서보의 ID 가 같아진다.")
        return 2
    if not (1 <= new <= 253):
        print(f"[거부] 새 ID {new} 가 범위(1~253) 밖이다.")
        return 2
    print(f"ID {old} ({JOINT.get(old,'?')})  →  {new} ({JOINT.get(new,'?')})")
    print()
    print("바꾸기 전 확인:")
    if not alive(board, old):
        print(f"  [거부] ID {old} 가 응답하지 않는다. 연결부터 확인할 것.")
        return 2
    print(f"  ID {old} 응답함 — 바꿀 대상 확인")
    if alive(board, new):
        print(f"  [거부] ID {new} 가 이미 **응답한다.** 그대로 바꾸면 두 서보가")
        print(f"         같은 ID 가 되어 둘 다 같은 명령에 움직인다. 관절이 다르니")
        print(f"         한쪽은 기구 한계에 처박혀 스톨한다 — 모터가 타는 조건이다.")
        return 2
    print(f"  ID {new} 비어 있음 — 충돌 없음")
    print()
    if not yes:
        print("⚠️  같은 ID 를 가진 서보가 버스에 둘 이상 있으면 **둘 다** 바뀐다.")
        try:
            if input("    진행하려면 y: ").strip().lower() != "y":
                print("    중단했다.")
                return 1
        except EOFError:
            print("    (입력 없음 — 중단)")
            return 1
    board.bus_servo_set_id(int(old), int(new))
    time.sleep(0.5)
    print()
    print("바꾼 뒤 확인:")
    ok_new, ok_old = alive(board, new), alive(board, old)
    print(f"  ID {new} 응답: {'O' if ok_new else 'X'}")
    print(f"  ID {old} 응답: {'O' if ok_old else 'X'}  (사라져야 정상)")
    if ok_new and not ok_old:
        print(f"\n[성공] ID {old} → {new} 로 바뀌었다.")
        return 0
    if ok_new and ok_old:
        print("\n[경고] 둘 다 응답한다. 같은 ID 서보가 둘이었을 수 있다.")
        return 2
    print("\n[실패] 새 ID 가 응답하지 않는다. 전원과 연결을 확인할 것.")
    return 2


def set_torque(board, ids, on):
    ok, bad = [], []
    for i in ids:
        try:
            # ⚠️ 인자를 뒤집는다. 이 보드는 0x0B 가 풀기, 0x0C 가 걸기다.
            #    not on 을 빼면 --off 가 토크를 **거는** 명령이 된다.
            board.bus_servo_enable_torque(int(i), not bool(on))
            ok.append(i)
        except Exception as e:
            bad.append((i, str(e)))
    return ok, bad


def confirm(msg):
    print(f"⚠️  {msg}")
    try:
        return input("    계속하려면 y: ").strip().lower() == "y"
    except EOFError:
        print("    (입력 없음 — 중단)")
        return False


def main():
    ap = argparse.ArgumentParser(description="ROSpider 서보 토크/상태 도구")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--scan", action="store_true", help="상태 점검 (읽기만)")
    g.add_argument("--watch", nargs="?", type=float, const=3.0, default=None,
                   metavar="초",
                   help="실시간 감시. 온도 추세와 위치 흐름으로 토크 여부를 "
                        "스캔 표가 그대로 갱신된다. 기본 3초. Ctrl-C 로 멈춤")
    g.add_argument("--find", action="store_true",
                   help="ID 1~30 을 훑어 길 잃은 서보를 찾는다 (읽기만). "
                        "목 서보를 다리로 옮겼을 때처럼 ID 가 안 맞는 경우용")
    g.add_argument("--off", action="store_true", help="토크 풀기 (주저앉음)")
    g.add_argument("--on", action="store_true", help="토크 걸기")
    ap.add_argument("--temp-limit", type=int, default=0, dest="temp_limit",
                    help="과열 보호 임계값 [°C]. 예: 70")
    ap.add_argument("--ids", default="", help="대상 ID. 예: 1,2,7 (기본 1~18)")
    ap.add_argument("--device", default="/dev/rrc")
    ap.add_argument("--set-id", default="", dest="set_id", metavar="기존:새것",
                    help="서보 ID 를 바꾼다. 예: --set-id 20:9")
    ap.add_argument("--yes", action="store_true", help="확인 질문 건너뛰기")
    ap.add_argument("--log", default="~/servo_log.csv",
                    help="측정 기록을 덧붙일 CSV. 기본 ~/servo_log.csv")
    ap.add_argument("--no-log", action="store_true", dest="no_log",
                    help="기록하지 않는다")
    ap.add_argument("--tag", default="",
                    help="기록에 붙일 메모. 예: --tag 재조립후")
    ap.add_argument("--force", action="store_true",
                    help="포트를 누가 쥐고 있어도 강행 (패킷이 섞일 수 있다)")
    a = ap.parse_args()

    ids = ([int(x) for x in a.ids.replace(" ", "").split(",") if x]
           if a.ids else SERVO_IDS)

    logp = None if a.no_log else os.path.expanduser(a.log)

    print("=" * 62)
    print("ROSpider 서보 토크/상태 도구")
    print("=" * 62)

    held = port_holder(a.device)
    if held:
        print(f"[점유] {a.device} 를 다른 프로세스가 쓰고 있다:")
        for ln in held.splitlines():
            print(f"    {ln}")
        print()
        if not a.force:
            svcs = holder_services(held)
            print("같은 시리얼 포트에 둘이 쓰면 패킷이 섞인다. 먼저 멈출 것:")
            for s in svcs:
                if s.startswith("kill:"):
                    _, pid, cmd = s.split(":", 2)
                    print(f"    kill {pid}")
                    print(f"        (서비스가 아니라 그냥 떠 있는 프로세스다 — {cmd})")
                else:
                    print(f"    sudo systemctl stop {s}")
            print("끝난 뒤 되돌리기:")
            for s in svcs:
                print(f"    sudo systemctl start {s}")
            print()
            print("(그래도 강행하려면 --force)")
            return 2
        print("--force 로 강행한다. 패킷이 섞일 수 있다.")
        print()

    board, err = open_board(a.device)
    if board is None:
        print(f"[실패] {err}")
        return 2

    if a.set_id:
        try:
            o, n = (int(x) for x in a.set_id.split(":"))
        except ValueError:
            print("[거부] 형식은 기존:새것 이다. 예: --set-id 20:9")
            return 2
        return set_id(board, o, n, a.yes)

    if a.watch is not None:
        return watch(board, ids, a.watch, logp, a.tag or "watch")

    if a.find:
        print("ID 1~30 을 훑는다. 다리는 1~18 이고, 그 밖에 응답하는 것이")
        print("있으면 옮겨 심은 서보다 (목 서보 등). 읽기만 한다.\n")
        found = [i for i in range(1, 31)
                 if i not in scan(board, list(range(1, 31)), logp, a.tag or "find")]
        stray = [i for i in found if i > 18]
        missing = [i for i in range(1, 19) if i not in found]
        print()
        if stray:
            print(f"[발견] 다리 범위 밖에서 응답하는 ID: {stray}")
            print("       옮겨 심은 서보로 보인다. 빈 자리의 ID 로 바꿔야 한다.")
        if missing:
            print(f"[비었음] 응답 없는 다리 ID: "
                  f"{[(i, JOINT.get(i,'?')) for i in missing]}")
        if stray and missing:
            print()
            print(f"→ ID {stray[0]} 를 {missing[0]}({JOINT.get(missing[0],'?')}) "
                  f"로 바꾸면 맞는다.")
            print("  ⚠️ ID 변경은 **그 서보 하나만 버스에 연결한 상태**에서 할 것.")
            print("     여럿 물린 채 바꾸면 전부 같은 ID 가 된다.")
        if not stray and not missing:
            print("[정상] 1~18 이 모두 응답하고, 범위 밖 서보도 없다.")
        return 0

    if a.scan or not (a.off or a.on or a.temp_limit):
        scan(board, ids, logp, a.tag or "scan")
        if not (a.off or a.on or a.temp_limit):
            return 0

    if a.temp_limit:
        n = 0
        for i in ids:
            try:
                board.bus_servo_set_temp_limit(int(i), a.temp_limit)
                n += 1
            except Exception:
                pass
        print(f"[완료] {n}/{len(ids)} 개에 과열 임계값 {a.temp_limit}°C 설정")
        if not (a.off or a.on):
            return 0

    if a.off and not a.yes:
        if not confirm("토크를 풀면 로봇은 그 자리에서 주저앉는다. "
                       "받침대에 올렸거나 몸통을 잡고 있나?"):
            return 1

    ok, bad = set_torque(board, ids, on=a.on)
    verb = "걸었다" if a.on else "풀었다"
    print(f"[완료] {len(ok)}/{len(ids)} 개 토크를 {verb}.")
    for i, e in bad[:6]:
        print(f"    ID {i} 실패: {e}")
    if a.off:
        print()
        print("확인: 다리를 손으로 살짝 밀어 스르륵 움직이면 풀린 것이다.")
        print("      (살짝만. 억지로 꺾으면 그게 스톨이다)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
