#!/usr/bin/env python3
"""tag_line.py - 판의 작은 태그(ID 1)로 용접선 위치를 재고, 레이저가 그 선을 따라가게 19/21번을 역기구학으로 보낸다.

로봇이 어디에 멈추든 매번 태그를 다시 잰다. 레이저 방향은 laser_calib.py 로 잰 ~/laser/laser_ray.json
(없으면 모델: link4 z 방향). 기구학·입출력은 laser_kin.py.

순서
 1. 레이저 자세(laser_pose.json, 19번은 지금 위치 유지)로 이동 -> 태그 측정 (중앙값)
 2. 서보 실제 위치 + URDF 카메라 장착값으로 태그를 팔 좌표로
 3. 용접선 = 태그 중심에서 인쇄된 아래쪽으로 --seam_cm, 방향 = 태그 가로
 4. 선 위 점마다 레이저 직선이 그 점을 지나는 (19, 21) 계산 (22·23 고정) -> 긋기 -> 19번 토크 풂

사용 (로봇, 카메라 켜진 상태: bash ~/laser/cam_snap.sh)
  python3 tag_line.py --show            # 재고 계산만
  python3 tag_line.py                   # 긋기 (레이저 ON)
  python3 tag_line.py --off_up -1       # 그래도 남는 오차가 있으면 (판 위 방향 cm)
"""
import argparse, json, math, os, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import laser_kin as K

ap = argparse.ArgumentParser()
ap.add_argument("--seam_cm", type=float, default=K.SEAM_CM)
ap.add_argument("--off_up", type=float, default=0.4, help="목표선을 판 위 방향으로 [cm] (2026-12-13 사용자가 눈으로 맞춘 값, 22번 기준. 21번이면 -1.7)")
ap.add_argument("--level", type=int, default=1, help="1: 선을 팔 좌표에서 수평으로 (태그 기울기 무시), 0: 태그 가로 방향 그대로")
ap.add_argument("--tilt_cm", type=float, default=0.3, help="왼쪽 끝을 오른쪽 끝보다 이만큼 낮게 [cm] (- 면 높게)")
ap.add_argument("--off_out", type=float, default=0.0, help="목표선을 판에서 로봇 쪽으로 [cm]")
ap.add_argument("--end_up", type=float, default=0.0, help="양 끝을 가운데보다 위로 [cm] (끝이 처지면 +)")
ap.add_argument("--half_cm", type=float, default=12.5, help="가운데에서 양쪽으로 [cm] (25cm 선)")
ap.add_argument("--seg_cm", type=float, default=0.8)
ap.add_argument("--weave_cm", type=float, default=0.0, help="위빙 폭: 용접선에서 위아래로 [cm] (0 이면 직선). 0.35 추천 (0.25 는 서보가 군데군데 안 움직임)")
ap.add_argument("--weave_shape", choices=["zigzag", "eight", "circle"], default="zigzag",
                help="zigzag: 삼각형(위아래 직선 왕복), eight: 8자, circle: 원")
ap.add_argument("--weave_pitch_cm", type=float, default=1.2, help="위빙 한 번(위-아래-위)에 앞으로 가는 거리 [cm]")
ap.add_argument("--weave_pts", type=int, default=8, help="위빙 한 번을 나누는 점 수")
ap.add_argument("--lead_cm", type=float, default=1.0)
ap.add_argument("--reverse", action="store_true", help="왼쪽 끝에서 오른쪽 끝으로 (22번이 올라가는 구간에서 걸렸다 튀어서, 내려가는 쪽이 많게, 2026-12-18)")
ap.add_argument("--sync19", action="store_true", help="위아래 서보를 19번 실제 위치에 맞춰 보냄 (19번이 늦어서 시작 처지고 끝 올라가는 것, 2026-12-19)")
ap.add_argument("--pan_lead", type=float, default=0, help="--sync19: 19번 명령을 진행 방향으로 이 칸 앞서 보냄 (19번이 ~5칸 못 미쳐 서는 것 보상)")
ap.add_argument("--start_move", type=float, default=2, help="--sync19: 19번이 시작 위치에서 이 칸 이상 움직이면 레이저 켬")
ap.add_argument("--sync_tail", type=float, default=1.5, help="--sync19: 마지막 명령 뒤 19번이 끝점에 올 때까지 레이저 켜고 기다리는 최대 [s]")
ap.add_argument("--end_off", action="store_true", help="마지막 명령 뒤 기다리기 전에 레이저 끔 (끝에서 위로 튀는 것 방지)")
ap.add_argument("--secs", type=float, default=None, help="긋는 시간 [s] (기본: 직선 8, 위빙 14)")
ap.add_argument("--measure_s", type=float, default=1.5)
ap.add_argument("--pose19", action="store_true", help="19번도 laser_pose.json 값으로 (기본: 지금 위치 유지)")
ap.add_argument("--check", type=int, default=0, help="긋기 전 가운데를 쏴서 카메라로 맞추는 횟수 (0 이면 안 함)")
ap.add_argument("--verify", action="store_true", help="양 끝·가운데를 쏴서 카메라로 확인만 (긋지 않음)")
ap.add_argument("--log", action="store_true", help="긋는 동안 19·21번 명령/실제 위치 기록")
ap.add_argument("--halves", action="store_true", help="양 끝에서 가운데로 반씩 (기본: 한쪽 끝에서 다른 쪽 끝까지 한 번에. 반씩이면 가운데 이음매가 보였음)")
ap.add_argument("--vert", type=int, choices=[21, 22], default=22,  # 22번이 훨씬 잘 따라감 (2026-12-13 기록)
                help="위아래를 맞출 서보: 21(팔꿈치, 22 고정) 또는 22(손목, 21 고정)")
ap.add_argument("--fb", type=float, default=0.0,  # 22번은 되먹임 없이 잘 따라가고, 켜면 턱이 생김
                help="위아래 서보 실제 위치 되먹임 세기 (0 이면 끔)")
ap.add_argument("--lift_bias", type=float, default=3.0,
                help="위아래 서보가 올라가는 구간에서 더 보낼 칸 (드는 쪽은 1~2칸 못 미침 -> 끝부분이 낮게 끊겨 보였음)")
ap.add_argument("--fb_max", type=float, default=10, help="위아래 서보 보정 최대 [칸]")
ap.add_argument("--approach", type=float, default=6, help="시작점에 갈 때 위아래 서보를 이만큼 위에서 내려오게 [칸]")
ap.add_argument("--show", action="store_true")
ap.add_argument("--dry", action="store_true")
a = ap.parse_args()
if a.secs is None:
    a.secs = 14.0 if a.weave_cm else 8.0
VJ, FIX = (K.J21, K.J22) if a.vert == 21 else (K.J22, K.J21)    # 위아래로 움직일 서보, 고정할 서보

pose = {int(k): int(v) for k, v in json.load(open(K.POSE_FILE)).items() if k.isdigit()}
ray = K.load_ray()
print(f"[레이저] {'laser_ray.json (모델과 %.1f°)' % ray[2]['angle_from_model_deg'] if ray[2] else '모델값 (laser_calib.py 안 함)'}", flush=True)
io = K.IO("tag_line")


def done(msg, code=0):
    io.laser(False); io.unload(K.PAN); print(msg, flush=True); io.close(); sys.exit(code)


h = io.hot((K.PAN, K.J21, K.J22, K.J23))
if h:
    done(f"{h[0]}번 {h[1]}°C: 식힌 뒤 다시", 1)
if not a.pose19:
    p = io.read(K.PAN)[0]
    if p is not None:
        pose[K.PAN] = p

# 1. 태그
io.send(2.0, list(pose.items())); io.spin(3.0)
tg = io.tag(a.measure_s)
if tg is None:
    done("태그 안 보임: 카메라 켜졌는지(cam_snap.sh)", 1)
tc, Rc, nt = tg

# 2. 팔 좌표로
cur = {i: (io.read(i)[0] or pose[i]) for i in (K.PAN, K.J21, K.J22)}
Tc = K.link4(cur[K.PAN], cur[K.J21], cur[K.J22]) @ K.L4_CAM
R = Tc[:3, :3]
tag = R @ tc + Tc[:3, 3]
up, out, side = R @ (-Rc[:, 1]), R @ Rc[:, 2], R @ Rc[:, 0]     # 인쇄된 위, 판에서 나오는 방향, 가로

# 3. 용접선
seam = tag + (-a.seam_cm + a.off_up) / 100 * up + a.off_out / 100 * out
d = side if side[1] > 0 else -side
if a.level:   # 태그가 판에 살짝 기울게 붙으면 선도 기욺 (25cm 에 0.5cm, 2026-12-14) -> 팔 좌표에서 수평으로
    d = np.array([d[0], d[1], 0.0]) / np.hypot(d[0], d[1])
if a.tilt_cm:  # 왼쪽(+y) 끝을 오른쪽 끝보다 tilt_cm 만큼 낮게 (선 길이 2*half_cm 기준)
    d = d + np.array([0.0, 0.0, -a.tilt_cm / (2 * a.half_cm)]); d /= np.linalg.norm(d)
print(f"[태그] {nt}번, 카메라에서 {np.linalg.norm(tc)*100:.1f}cm | 팔 좌표 {np.round(tag*100, 1)} cm, 위방향 z {up[2]:+.2f}", flush=True)
print(f"[용접선] 중심 {np.round(seam*100, 1)} cm, 방향 {np.round(d, 2)} | 서보 19={cur[K.PAN]} 21={cur[K.J21]} 22={cur[K.J22]}", flush=True)

# 4. 가운데를 한 번 쏴서 카메라로 점 확인 -> 용접선과 위아래 차이만큼 목표를 옮김 (--check 번)
for it in range(0 if a.show else a.check):
    sol = K.solve(seam, pose[FIX], ray, cur[K.PAN], cur[VJ], VJ)
    if sol is None:
        done("용접선 가운데에 레이저가 못 닿음", 1)
    io.send(1.0, [(K.PAN, sol[0]), (VJ, sol[1])]); io.spin(1.4)
    q = {i: (io.read(i)[0] or pose[i]) for i in (K.PAN, K.J21, K.J22)}
    tg2 = io.tag(0.8)
    if tg2 is None:
        print(f"[확인 {it}] 태그 안 보임 -> 확인 생략", flush=True); break
    dt_ = io.dot(save=os.path.expanduser(f"~/laser/check_{it}.jpg"))
    if dt_ is None:
        print(f"[확인 {it}] 레이저 점 못 찾음 -> 확인 생략", flush=True); break
    P = io.on_plane(dt_[:2], dt_[2], tg2[0], tg2[1])
    above = (P - tg2[0]) @ (-tg2[1][:, 1]) + a.seam_cm / 100 - a.off_up / 100
    T2 = K.link4(q[K.PAN], q[K.J21], q[K.J22]) @ K.L4_CAM
    side_err = ((T2[:3, :3] @ P + T2[:3, 3]) - seam) @ d
    print(f"[확인 {it}] 점이 목표선보다 {above*100:+.1f}cm (위 +), 옆 {side_err*100:+.1f}cm", flush=True)
    if abs(above) < 0.3e-2:
        break
    seam = seam - above * up
    if abs(above) > 0.05:
        done(f"차이가 {above*100:.1f}cm 로 너무 큼: 태그·레이저 확인", 1)

# 5. 경로
half, lead = a.half_cm / 100, a.lead_cm / 100
W, pitch = a.weave_cm / 100, a.weave_pitch_cm / 100
seg = pitch / a.weave_pts if W else a.seg_cm / 100
n = max(2, math.ceil(2 * half / seg))
n += n % 2                                                     # 짝수: 가운데 점이 정확히 0
ss = [-half - lead] + [-half + 2 * half * k / n for k in range(n + 1)] + [half + lead]   # 양 끝에 도움닫기 점
path, x = [], (cur[K.PAN], cur[VJ])
for s in ss:
    lift = a.end_up / 100 * (s / half) ** 2                  # 가운데 0, 양 끝 end_up (끝이 처지는 것 보정)
    along = 0.0
    if W and -half <= s <= half:   # 위빙: 선을 따라가며 반지름 W 인 원을 그림 (용접선이 원의 가운데)
        th = 2 * math.pi * (s + half) / pitch
        if a.weave_shape == "zigzag":    # 삼각파: 위 끝 -> 아래 끝 -> 위 끝을 직선으로
            f = (th / (2 * math.pi)) % 1.0
            lift += W * (1 - 4 * f if f < 0.5 else 4 * f - 3)
        elif a.weave_shape == "eight":   # 위아래 한 번 갈 때 앞뒤로 두 번 -> 세운 8자
            along, lift = 0.5 * W * math.sin(2 * th), lift + W * math.sin(th)
        else:
            along, lift = -W * math.sin(th), lift + W * math.cos(th)
    sol = K.solve(seam + (s + along) * d + lift * up, pose[FIX], ray, *x, vert=VJ)
    if sol is None:
        done(f"용접선 {s*100:+.1f}cm 지점에 레이저가 못 닿음", 1)
    path.append(sol); x = sol
print("[경로] (19,21): " + " ".join(f"({p:.0f},{q:.0f})" for p, q in path), flush=True)
if a.verify:   # 왼쪽 끝 · 가운데 · 오른쪽 끝을 쏴서 카메라로 점 위치 확인 (긋지 않음)
    for name, k in (("오른쪽 끝", 1), ("가운데", 1 + n // 2), ("왼쪽 끝", len(path) - 2)):
        io.send(1.0, [(K.PAN, path[k][0]), (VJ, path[k][1])]); io.spin(1.4)
        tg2 = io.tag(0.8); dt_ = io.dot(save=os.path.expanduser(f"~/laser/verify_{k}.jpg"))
        if tg2 is None or dt_ is None:
            print(f"[검사] {name}: 태그 또는 점 못 찾음", flush=True); continue
        P = io.on_plane(dt_[:2], dt_[2], tg2[0], tg2[1])
        above = (P - tg2[0]) @ (-tg2[1][:, 1]) + a.seam_cm / 100
        print(f"[검사] {name}: 점 픽셀 ({dt_[0]:.0f},{dt_[1]:.0f}), 용접선보다 {above*100:+.1f}cm (위 +)", flush=True)
    done("[끝] --verify")
if a.show:
    done("[끝] --show: 계산만 함")

def sweep_sync19(seg, dt, t0):
    """--sync19: 위아래 서보(VJ)를 시간표가 아니라 19번 '실제' 위치에 맞춰 보낸다.
    19번은 시작에서 1초쯤 안 움직이고 내내 뒤처지는데 22번은 시간표대로 먼저 가서, 긋는 방향과 상관없이
    시작은 내려가고 끝은 올라갔음 (2026-12-19). 경로의 (19, VJ) 점들로 19 -> VJ 값을 보간해서,
    레이저가 실제로 와 있는 좌우 위치의 높이로 VJ 를 보낸다. 19번 명령은 원래 시간표 그대로.
    lift_bias 는 '그 자리에서 계획 경로가 올라가는 쪽인지'로 정함 (19번이 멈춰 있을 때 켰다 껐다 하면 떨림)."""
    xs = np.array([s[0] for s in seg], float); ys = np.array([s[1] for s in seg], float)
    o = np.argsort(xs); xs, ys = xs[o], ys[o]
    vj = lambda r: float(np.interp(r, xs, ys))
    step = 3.0 if seg[-1][0] >= seg[0][0] else -3.0          # 진행 방향으로 3칸 앞
    rising = lambda r: vj(r + step) > vj(r) + 0.05
    end19 = seg[-1][0]
    r19 = io.read(K.PAN)[0]
    start19, lit = r19, a.dry        # 19번은 명령이 5칸쯤 앞서야 움직여서 시작에서 1초 서 있음 -> 그동안 레이저 끔
    log = []

    def send_vj(r, d):
        tgt = vj(r)
        io.send(d, [(VJ, tgt + (a.lift_bias if rising(r) else 0.0))])
        return tgt

    for k, (p19, _) in enumerate(seg[1:], 1):
        r = r19 if r19 is not None else seg[k - 1][0]
        tgt = vj(r)
        # 19번은 명령보다 ~5칸 못 미쳐 서고, 차이가 5칸 넘어야 움직여서 멈췄다 12칸씩 튐 (2026-12-19)
        # -> 진행 방향으로 --pan_lead 칸 앞서 보내면 계속 움직이고 원래 자리 근처에 섬
        lead = a.pan_lead if step > 0 else -a.pan_lead
        io.send(dt, [(K.PAN, p19 + lead), (VJ, tgt + (a.lift_bias if rising(r) else 0.0))])
        time.sleep(max(0.0, t0 + k * dt - 0.03 - time.monotonic()))
        r19 = io.read(K.PAN)[0]      # 다음 점에 쓸 19번 실제 위치 (~20ms, 원래 읽던 VJ 대신)
        if not lit and (start19 is None or (r19 is not None and abs(r19 - start19) >= a.start_move)):
            io.laser(True); lit = True   # 19번이 출발함 (도움닫기 1cm 안이라 선은 안 짧아짐)
        if a.log:
            log.append((k, round(p19), r19, round(tgt)))
        time.sleep(max(0.0, t0 + k * dt - time.monotonic()))
    # 19번이 끝점에 올 때까지 레이저 켠 채 VJ 를 따라 보냄 (그래야 선이 끝까지 감), 최대 --sync_tail 초
    t1 = time.monotonic()
    while r19 is not None and abs(r19 - end19) > 2 and time.monotonic() - t1 < a.sync_tail:
        send_vj(r19, 0.15); time.sleep(0.12)
        r19 = io.read(K.PAN)[0]
    io.laser(False)
    time.sleep(0.3)
    if a.log:
        print("[기록 sync19] k: 19 명령/실제 -> VJ 목표", flush=True)
        for k, c19, r, t in log:
            print(f"  {k:2d}: 19 {c19}/{r} -> {VJ} {t}", flush=True)


def sweep(seg, secs, tag):
    """seg 의 첫 점(유격 없애는 도움닫기 점)으로 가서 레이저 켜고 끝 점까지.
    21번은 팔 무게를 드는 쪽으로 1~2칸씩 올리라는 명령에는 안 움직인다 (2026-12-13 기록: 명령 440->446 동안 실제 440).
    매 점마다 실제 위치를 읽어 모자란 만큼 쌓아서 더 보낸다 (적분 보정, ±--fb_max 칸)."""
    # 시작점은 위에서 내려오며 잡는다: 올라가며 가면 2~3칸 못 미쳐 멈춰 선 시작이 낮게 끊겨 보였음 (2026-12-13)
    io.send(1.2, [(K.PAN, seg[0][0]), (VJ, seg[0][1] + a.approach)]); time.sleep(1.4)
    io.send(0.6, [(VJ, seg[0][1])]); time.sleep(0.8)
    if a.log:
        print(f"[시작점] {VJ}번 목표 {seg[0][1]:.0f}, 실제 {io.read(VJ)[0]}", flush=True)
    if not a.dry and not a.sync19:   # --sync19 는 19번이 실제로 출발한 뒤에 켬 (sweep_sync19)
        io.laser(True)
    print(f"[긋기 {tag}] {secs:.1f}초, 레이저 {'끔(dry)' if a.dry else 'ON'}", flush=True)
    dt = secs / (len(seg) - 1); t0 = time.monotonic()
    log, corr, r21 = [], 0.0, None
    if a.sync19:
        sweep_sync19(seg, dt, t0)
        return
    for k, (p19, p21) in enumerate(seg[1:], 1):
        if a.fb and r21 is not None:
            corr = max(-a.fb_max, min(a.fb_max, corr + a.fb * (seg[k - 1][1] - r21)))
        bias = a.lift_bias if p21 > seg[k - 1][1] + 0.05 else 0.0     # 올라가는 구간만 (위빙도: 안 하면 위쪽 꼭짓점이 덜 올라가 지그재그 가운데가 용접선보다 내려감)
        io.send(dt, [(K.PAN, p19), (VJ, p21 + corr + bias)])
        time.sleep(max(0.0, t0 + k * dt - 0.03 - time.monotonic()))
        r21 = io.read(VJ)[0]     # 이번 구간 끝의 실제 위치 (~20ms)
        if a.log:
            log.append((k, round(p19), round(p21), io.read(K.PAN)[0], r21, round(corr + bias)))
        time.sleep(max(0.0, t0 + k * dt - time.monotonic()))
    if a.end_off:               # 끝 대기 동안 22번이 밀린 칸을 한 번에 따라잡아 위로 튐 (2026-12-18) -> 먼저 끔
        io.laser(False)
    time.sleep(dt + 0.1)        # 마지막 구간을 다 움직일 때까지 (19번은 명령보다 늦게 따라옴)
    io.laser(False)
    if a.log:
        print(f"[기록 {tag}] k: 19 명령/실제, {VJ} 목표/실제 (보정)", flush=True)
        for k, c19, c21, r19, r, c in log:
            diff = "?" if r is None else f"{r - c21:+d}"
            print(f"  {k:2d}: 19 {c19}/{r19}  {VJ} {c21}/{r} (보정 {c:+d}, 차이 {diff})", flush=True)


try:
    if a.reverse:   # 왼쪽 끝(도움닫기) -> 오른쪽 끝
        sweep(path[:0:-1], a.secs, "한 번에, 왼쪽부터")
    elif not a.halves:
        sweep(path[:-1], a.secs, "한 번에")
    else:
        # 양 끝 -> 가운데로 반씩. 21번은 가운데가 가장 낮아서 이렇게 하면 내려가는 쪽으로만 움직인다
        # (팔 무게와 같은 방향이라 잘 따라감. 올라가는 쪽은 끊어서 따라가 선이 처져 보였음)
        c = 1 + n // 2
        sweep(path[:c + 1], a.secs / 2, "오른쪽 끝->가운데")
        sweep(path[:c - 1:-1], a.secs / 2, "왼쪽 끝->가운데")
finally:
    io.laser(False)
    io.send(1.0, list(pose.items())); time.sleep(1.1)
    io.unload(K.PAN)
    print("[끝] 레이저 끔, 가운데 자세로, 19번 토크 풂", flush=True)
    io.close()
