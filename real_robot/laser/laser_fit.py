#!/usr/bin/env python3
"""laser_fit.py - 카메라로 레이저 점을 보고 용접선에 맞춘 뒤 긋는다.

계산만 믿고 쏘면 자세·보정값이 조금만 달라도 선이 통째로 위/아래로 빗나간다 (2026-12-17: 21번 자세를 바꾸니 크게 아래로).
그래서 긋기 전에 tag_line.py --verify 로 오른쪽 끝·가운데·왼쪽 끝에 점을 쏴서 카메라로
'점이 용접선보다 몇 cm 위/아래' 를 재고, 그만큼 고친다:
  가운데 차이       -> --off_up  (선 전체를 위/아래로)
  양 끝 차이(좌-우) -> --tilt_cm (선 기울기)
  양 끝 평균-가운데 -> --end_up  (양 끝이 처지거나 뜨는 것)
세 점이 모두 --tol_cm 안에 들어오면(최대 --iters 번 고침) 그 값으로 긋는다.

  python3 ~/laser/laser_fit.py --seam_cm 10.66            # 맞추고 긋기
  python3 ~/laser/laser_fit.py --seam_cm 10.66 --no_draw  # 맞추기만 (값만 출력)
다른 tag_line.py 옵션은 그대로 넘어간다. 결과는 /tmp/laser_fit.json.
"""
import argparse, json, os, re, subprocess, sys

ap = argparse.ArgumentParser()
ap.add_argument("--seam_cm", type=float, required=True)
ap.add_argument("--off_up", type=float, default=0.0)
ap.add_argument("--tilt_cm", type=float, default=0.3)   # tag_line.py 기본과 같게
ap.add_argument("--end_up", type=float, default=0.0)
ap.add_argument("--tol_cm", type=float, default=0.2)
ap.add_argument("--iters", type=int, default=3)
ap.add_argument("--max_fix_cm", type=float, default=6.0, help="한 번에 이보다 크게 고쳐야 하면 이상한 것 -> 중단")
ap.add_argument("--no_draw", action="store_true")
a, rest = ap.parse_known_args()
TL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tag_line.py")
cur = dict(off_up=a.off_up, tilt_cm=a.tilt_cm, end_up=a.end_up)


def args(c):
    return ["--seam_cm", f"{a.seam_cm}", "--off_up", f"{c['off_up']:.2f}",
            "--tilt_cm", f"{c['tilt_cm']:.2f}", "--end_up", f"{c['end_up']:.2f}"] + rest


def verify(c):
    r = subprocess.run([sys.executable, "-u", TL, "--verify"] + args(c), capture_output=True, text=True)
    e = {}
    for name, key in (("오른쪽 끝", "R"), ("가운데", "C"), ("왼쪽 끝", "L")):
        m = re.search(rf"\[검사\] {name}: .*용접선보다 ([+-]?[\d.]+)cm", r.stdout)
        if m:
            e[key] = float(m.group(1))
    for ln in r.stdout.splitlines():
        if ln.startswith("[검사]") or "못 닿음" in ln or "안 보임" in ln:
            print("   " + ln, flush=True)
    return e


hist = []
for it in range(a.iters + 1):
    e = verify(cur)
    hist.append(dict(cur, err=e))
    if len(e) < 3:
        print(f"[맞추기] 점 3개 중 {len(e)}개만 찾음 -> 중단 (레이저·카메라 확인)", flush=True)
        json.dump(dict(ok=False, hist=hist), open("/tmp/laser_fit.json", "w"), ensure_ascii=False, indent=1); sys.exit(1)
    print(f"[맞추기 {it}] off_up {cur['off_up']:+.2f} tilt {cur['tilt_cm']:+.2f} end_up {cur['end_up']:+.2f} | "
          f"점-용접선: 오른쪽 {e['R']:+.1f} 가운데 {e['C']:+.1f} 왼쪽 {e['L']:+.1f} cm", flush=True)
    if max(abs(v) for v in e.values()) <= a.tol_cm:
        break
    if it == a.iters:
        print("[맞추기] 횟수 끝 (마지막 값으로 그음)", flush=True); break
    fix = dict(off_up=-e["C"], tilt_cm=e["L"] - e["R"], end_up=-((e["L"] + e["R"]) / 2 - e["C"]))
    if max(abs(v) for v in fix.values()) > a.max_fix_cm:
        print(f"[맞추기] 고칠 양이 너무 큼 {fix} -> 중단", flush=True)
        json.dump(dict(ok=False, hist=hist), open("/tmp/laser_fit.json", "w"), ensure_ascii=False, indent=1); sys.exit(1)
    for k in cur:
        cur[k] += fix[k]

json.dump(dict(ok=True, final=cur, hist=hist), open("/tmp/laser_fit.json", "w"), ensure_ascii=False, indent=1)
print(f"[맞추기] 최종 --off_up {cur['off_up']:.2f} --tilt_cm {cur['tilt_cm']:.2f} --end_up {cur['end_up']:.2f}", flush=True)
if not a.no_draw:
    sys.exit(subprocess.run([sys.executable, "-u", TL] + args(cur)).returncode)
