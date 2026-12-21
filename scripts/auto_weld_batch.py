"""auto_weld.py를 높이별로 여러 번 돌려서 성공률과 팁 오차를 정리 (Isaac Sim 5.1 headless)

실행마다 시작 위치(±5cm)와 방향(±5°)에 랜덤 오프셋을 준다 (seed = 실행 번호).
실행이 하나 끝날 때마다 <summary>.jsonl에 한 줄씩 이어 쓴다 (중간에 꺼져도 앞의 결과가 남음. batch_start로 어느 배치인지 구분).

실행:
    source env_isaacsim51/bin/activate
    OMNI_KIT_ACCEPT_EULA=YES python scripts/auto_weld_batch.py
    OMNI_KIT_ACCEPT_EULA=YES python scripts/auto_weld_batch.py --heights 0.15 --runs 5 --extra --no-tilt-pref
"""
import argparse
import json
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

parser = argparse.ArgumentParser()
parser.add_argument("--heights", type=float, nargs="+", default=[0.05, 0.15, 0.25])
parser.add_argument("--runs", type=int, default=10)
parser.add_argument("--start-dist", type=float, default=1.0)
parser.add_argument("--summary", default="batch_summary")
parser.add_argument("--out", default=os.path.join(ROOT, "out", "auto_weld"), help="결과 폴더 (auto_weld.py의 --out으로도 넘김)")
parser.add_argument("--extra", nargs=argparse.REMAINDER, default=[], help="auto_weld.py에 그대로 넘길 옵션")
args = parser.parse_args()
notilt = "--no-tilt-pref" in args.extra
track = "--track" in args.extra
odom = args.extra[args.extra.index("--odom-noise") + 1] if "--odom-noise" in args.extra else None
OUT = os.path.abspath(args.out)

os.makedirs(OUT, exist_ok=True)
JSONL = os.path.join(OUT, args.summary + ".jsonl")
BATCH_START = time.strftime("%Y-%m-%dT%H:%M:%S")
runs = []
for z in args.heights:
    for seed in range(args.runs):
        tag = f"z{z * 100:.0f}_d{args.start_dist * 100:.0f}_s{seed}" + ("_notilt" if notilt else "") + ("_track" if track else "") + (f"_odom{odom}" if odom else "")
        path = os.path.join(OUT, tag + ".json")
        if os.path.isfile(path):
            os.remove(path)
        cmd = [sys.executable, os.path.join(ROOT, "scripts", "auto_weld.py"), "--headless", "--seam-z", str(z),
               "--start-dist", str(args.start_dist), "--seed", str(seed), "--out", OUT] + args.extra
        try:
            subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=600, env={**os.environ, "OMNI_KIT_ACCEPT_EULA": "YES"})
        except subprocess.TimeoutExpired:
            pass
        r = json.load(open(path, encoding="utf-8")) if os.path.isfile(path) else {"success": False, "stages": [], "crashed": True}
        r.update({"tag": tag, "seam_z": z, "seed": seed})
        runs.append(r)
        with open(JSONL, "a", encoding="utf-8") as f:   # 실행마다 바로 디스크에 씀
            f.write(json.dumps({"batch_start": BATCH_START, **r}, ensure_ascii=False) + "\n")
            f.flush()
            os.fsync(f.fileno())
        w = r.get("weld", {})
        failed = next((s["stage"] for s in r.get("stages", []) if not s["success"]), "결과 파일 없음" if r.get("crashed") else "-")
        tr = r.get("track")
        print(f"RUN {tag:<22} {'성공' if r['success'] else '실패'} | 실패 단계 {failed:<8} | 실제 선 기준 {w.get('true_cover_cm', float('nan')):.1f}cm ({w.get('true_cover_ratio', float('nan')) * 100:.1f}%) | "
              f"팁 평균/최대 {w.get('err_mean_mm', float('nan')):.1f} / {w.get('err_max_mm', float('nan')):.1f}mm | "
              f"실제 선 기준 도착 오차 {r.get('walk', {}).get('true_err_cm', float('nan')):.1f}cm | "
              f"걷기 오차(제어가 본 값) {((r.get('walk', {}).get('goal_xy', [0, 0])[0] - r.get('walk', {}).get('final_xy', [0, 0])[0]) ** 2 + (r.get('walk', {}).get('goal_xy', [0, 0])[1] - r.get('walk', {}).get('final_xy', [0, 0])[1]) ** 2) ** 0.5 * 100:.1f}cm | "
              f"판 접촉 다리 {json.dumps(r.get('contacts', {}).get('legs', {}), ensure_ascii=False)} 팔 {json.dumps(r.get('contacts', {}).get('arm', {}), ensure_ascii=False)}"
              + (f" | 다시 찾기 {len(tr)}번 (갱신 {sum(t['updated'] for t in tr)})" if tr is not None else ""), flush=True)

print(f"\nSUM {'높이(cm)':>7} | {'성공':>7} | {'용접까지 간 실행':>10} | {'팁 평균(mm)':>10} | {'팁 최대(mm): 실행 중 가장 큰 값':>22} | {'5mm 넘은 실행':>10} | {'실제 선 99% 이상':>10} | {'실제 선 기준 용접 비율 최소(%)':>18}")
for z in args.heights:
    rs = [r for r in runs if r["seam_z"] == z]
    ws = [r["weld"] for r in rs if "weld" in r]
    mean = sum(w["err_mean_mm"] for w in ws) / len(ws) if ws else float("nan")
    mx = max((w["err_max_mm"] for w in ws), default=float("nan"))
    print(f"SUM {z * 100:>9.0f} | {sum(r['success'] for r in rs):>4}/{len(rs):<3} | {len(ws):>14} | {mean:>12.1f} | {mx:>30.1f} | {sum(w['err_max_mm'] > 5.0 for w in ws):>13} | {sum(w.get('cover_ok', False) for w in ws):>13} | {min((w.get('true_cover_ratio', 0.0) for w in ws), default=float('nan')) * 100:>24.1f}")
json.dump(runs, open(os.path.join(OUT, args.summary + ".json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)
print("SUM 저장:", os.path.join(OUT, args.summary + ".json"), "/ 실행별 이어쓰기:", JSONL)
