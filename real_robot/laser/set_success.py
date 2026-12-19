#!/usr/bin/env python3
"""set_success.py - 에피소드 meta.json 에 성공 여부를 적는다 (눈으로 보고 나중에).

  python3 ~/laser/set_success.py y                 # 가장 최근 에피소드 성공
  python3 ~/laser/set_success.py n --note "끝이 튐"  # 실패, 메모
  python3 ~/laser/set_success.py y --ep ~/laser/vla_1219/set_1/ep_20261219_101500
"""
import argparse, glob, json, os

ap = argparse.ArgumentParser()
ap.add_argument("ok", choices=["y", "n", "?"])
ap.add_argument("--ep", default=None, help="기본: vla_1219 와 dataset 에서 가장 최근 것")
ap.add_argument("--note", default=None)
a = ap.parse_args()
if a.ep:
    ep = os.path.expanduser(a.ep)
else:
    eps = glob.glob(os.path.expanduser("~/laser/vla_1219/set_*/ep_*")) + glob.glob(os.path.expanduser("~/laser/dataset/ep_*"))
    ep = max(eps, key=os.path.basename)
p = os.path.join(ep, "meta.json")
m = json.load(open(p))
m["success"] = {"y": True, "n": False}.get(a.ok)
if a.note:
    m["review"] = a.note
json.dump(m, open(p, "w"), ensure_ascii=False, indent=1)
print(f"{ep}: success={m['success']}" + (f", {a.note}" if a.note else ""))
# 실패는 세트에 안 넣음 (사용자, 2026-12-19): vla_1219/set_N 에 있으면 vla_1219/fail 로 옮김 -> 세트는 성공만 5개씩
parent = os.path.dirname(ep)
if m["success"] is False and os.path.basename(parent).startswith("set_"):
    fail = os.path.join(os.path.dirname(parent), "fail")
    os.makedirs(fail, exist_ok=True)
    os.rename(ep, os.path.join(fail, os.path.basename(ep)))
    print(f"-> {fail}/ 로 옮김 (세트에서 뺌)")
