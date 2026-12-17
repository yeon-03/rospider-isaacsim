#!/usr/bin/env python3
"""walk_key.py - 정해진 시간 동안 걷고, 키보드 s 로 언제든 부드럽게 멈춘다. (12/7: 새 deploy_safe, 3s 정책 기본)

  python3 walk_key.py                         30초 앞으로 (0.15 m/s), 정책 3s
  python3 walk_key.py --secs 20               20초
  python3 walk_key.py --vx 0 --vy 0.05 --secs 3   제자리에서 왼쪽으로 옆걸음 (- 면 오른쪽)
  python3 walk_key.py --vx 0 --wz 0.3 --secs 3    제자리에서 왼쪽으로 돌기 (- 면 오른쪽)
  python3 walk_key.py --exp 3p                정책 바꾸기 (3s 3r 3q 3p 3m)
  python3 walk_key.py --dry --act_kill 100    서보에 안 보냄 (키 동작만 확인, 로봇 안 움직임)

키
  s 또는 스페이스 : 정지  -> 정책이 배운 '제자리에 서기'(다리 안 듦)로 1.5초 -> 기본자세(2초) -> 앉기(3초)
  Ctrl+C          : s 와 똑같이 멈춘다
  (SSH 가 끊겨도: 신호가 끊기면 deploy_safe 가 0.5초 뒤 서고 2초 뒤 같은 순서로 앉는다)

멈추는 방법은 모두 같은 길을 탄다: 걷는 중 갑자기 끊지 않고, 먼저 제자리에 서서 걸음을 마친 뒤 천천히 앉는다.
일어서서 기다리는 시간을 없애려고, 일어서자마자 바로 걷기 시작한다 (서 있는 채로 토크를 오래 걸지 않음).

준비: 다른 창에서 cd ~/rl3p && ./walk.sh setup (서보 노드)
기록: ~/rl3p/logs/walk_key_last.txt (화면 출력), deploy_safe_*.npz (스텝 기록)
"""
import argparse
import os
import select
import signal
import subprocess
import sys
import termios
import threading
import time
import tty

import rclpy
from geometry_msgs.msg import Twist

HERE = os.path.dirname(os.path.abspath(__file__))


def say(msg):
    """SSH 가 끊긴 뒤 화면에 쓰다 에러가 나도 정지 순서가 멈추지 않게."""
    try:
        print(msg, flush=True)
    except OSError:
        pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--secs", type=float, default=30.0, help="걷는 시간 [s] (지나면 자동으로 s 와 같이 멈춤)")
    ap.add_argument("--vx", type=float, default=0.15, help="앞 속도 [m/s]")
    ap.add_argument("--vy", type=float, default=0.0, help="옆 속도 [m/s] (+ 왼쪽). 3r · 3s 정책만")
    ap.add_argument("--wz", type=float, default=0.0, help="회전 [rad/s] (+ 왼쪽)")
    ap.add_argument("--exp", default="3s", help="정책 (3s 3r 3q 3p 3m)")
    ap.add_argument("--dry", action="store_true", help="서보에 안 보냄 (로봇 안 움직임)")
    ap.add_argument("--topic", default="/aruco_stop/cmd")
    a, extra = ap.parse_known_args()      # extra 는 deploy_safe.py 로 넘김 (예: --skip)

    log_dir = os.path.join(HERE, "logs")
    os.makedirs(log_dir, exist_ok=True)
    log_path = os.path.join(log_dir, "walk_key_last.txt")
    # deploy 에 넉넉한 시간: IMU 2 + 일어서기 3.5 + 걷기 + 정지 대기 1.5 + 여유
    deploy_secs = a.secs + 15.0
    cmd = [sys.executable, "-u", os.path.join(HERE, "deploy_safe.py"),
           "--mode", "dry" if a.dry else "run", "--exp", a.exp, "--secs", f"{deploy_secs:.0f}",
           "--vx", f"{max(a.vx, 0.0)}", "--vy_max", f"{max(abs(a.vy), 0.1)}", "--wz_max", f"{max(abs(a.wz), 0.3)}",
           "--cmd_topic", a.topic] + extra
    logf = open(log_path, "w")
    # 새 세션으로 띄워서 SSH 가 끊겨도 deploy 는 스스로 정지 순서를 끝까지 밟는다
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                            start_new_session=True, text=True, bufsize=1,
                            # SIGINT 가 무시된 채로 물려받으면 deploy 가 Ctrl+C 정지를 못 받으므로 기본값으로 되돌림
                            preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))

    st = {"ready": False, "stop": False, "why": ""}

    def reader():
        for line in proc.stdout:
            logf.write(line); logf.flush()
            try:
                sys.stdout.write("\r" + line); sys.stdout.flush()
            except OSError:
                pass
            if "정책 시작" in line:
                st["ready"] = True

    threading.Thread(target=reader, daemon=True).start()

    def on_signal(signum, frame):            # SSH 끊김(SIGHUP) / 종료(SIGTERM) -> 정지
        st["stop"], st["why"] = True, f"신호 {signum}"
    signal.signal(signal.SIGHUP, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    rclpy.init()
    node = rclpy.create_node("walk_key")
    pub = node.create_publisher(Twist, a.topic, 10)

    def send(vx, vy=0.0, wz=0.0):
        m = Twist(); m.linear.x = float(vx); m.linear.y = float(vy); m.angular.z = float(wz); pub.publish(m)

    fd = sys.stdin.fileno()
    tty_ok = os.isatty(fd)
    old = termios.tcgetattr(fd) if tty_ok else None
    if tty_ok:
        tty.setcbreak(fd)
    say(f"\n[walk_key] {'DRY (안 움직임)' if a.dry else '실제 보행'}  정책 {a.exp}  {a.secs:.0f}초, 앞 {a.vx} 옆 {a.vy} 회전 {a.wz}  |  s 또는 스페이스 = 정지\n")

    t_walk = None
    try:
        while proc.poll() is None:
            # 키
            if tty_ok and select.select([sys.stdin], [], [], 0)[0]:
                ch = sys.stdin.read(1)
                if ch in ("s", "S", " "):
                    st["stop"], st["why"] = True, "s 키"
            now = time.monotonic()
            if st["ready"] and t_walk is None and not st["stop"]:
                t_walk = now
                say("\n[walk_key] 걷기 시작\n")
            if t_walk is not None and not st["stop"] and now - t_walk >= a.secs:
                st["stop"], st["why"] = True, f"{a.secs:.0f}초 끝"
            if st["stop"]:
                send(0.0)                     # deploy 가 1.5초 뒤 스스로 끝내고 천천히 앉는다
                st.setdefault("t_stop", now)
                if now - st["t_stop"] > 6.0 and not st.get("sigint"):   # 그래도 안 끝나면 Ctrl+C 로 같은 정지 순서
                    proc.send_signal(signal.SIGINT); st["sigint"] = True
                if not st.get("said"):
                    say(f"\n[walk_key] 정지 ({st['why']}) -> 제자리 서기 -> 기본자세 -> 앉기\n")
                    st["said"] = True
                    if t_walk is None:        # 걷기 전에 멈추면 deploy 는 vx 0 으로 서서 기다리므로 바로 끝내게 함
                        proc.send_signal(signal.SIGINT)
            elif t_walk is not None:
                send(a.vx, a.vy, a.wz)
            else:
                send(0.0)                     # 일어서는 중에는 0
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(0.05)                  # 20 Hz
    except KeyboardInterrupt:
        st["stop"], st["why"] = True, "Ctrl+C"
        say("\n[walk_key] 정지 (Ctrl+C) -> 제자리 서기 -> 기본자세 -> 앉기\n")
        if t_walk is None:
            proc.send_signal(signal.SIGINT)
        # 정지 신호를 계속 보내면서 deploy 가 앉을 때까지 기다림
        t_end = time.monotonic() + 12.0
        while proc.poll() is None and time.monotonic() < t_end:
            send(0.0)
            time.sleep(0.05)
    finally:
        if tty_ok:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        # deploy 가 아직 안 끝났으면 (예: 걷기 전 단계) Ctrl+C 를 보내 같은 정지 순서를 밟게 함
        if proc.poll() is None:
            t_end = time.monotonic() + 3.0
            while proc.poll() is None and time.monotonic() < t_end:
                send(0.0); time.sleep(0.05)
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=12.0)
            except subprocess.TimeoutExpired:
                say("[walk_key] deploy_safe 가 안 끝남. 로봇을 손으로 받치고: pkill -INT -f deploy_safe.py")
        time.sleep(0.2)
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
        logf.close()
        say(f"\n[walk_key] 끝. 기록: {log_path}")


if __name__ == "__main__":
    main()
