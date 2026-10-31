"""rospider.urdf -> rospider_mass.urdf : 질량을 실물(3.2kg)에 가깝게 고친 URDF를 만든다.

실행 (Isaac Sim 필요 없음, 시스템 python3로 됨):
    python3 scripts/make_mass_urdf.py
    python3 scripts/make_mass_urdf.py --total 3.25      # 저울로 잰 값이 있으면 그걸로

원본 URDF 질량이 틀린 이유 (2026-10-31 확인):
  - 원본 질량은 CAD 부피 x 1.0 g/cm³ 이다. 메시 부피로 역산하면 몸통/다리가 정확히 1.00.
    금속 기어 서보, 배터리, 보드가 반영 안 돼서 합이 1.66kg (실물 3.2kg).
  - end_XX (발끝 프레임) 링크 6개는 tibla_XX 메시를 그대로 복제한 것이다 (같은 위치, 같은 모양,
    같은 질량 32g). 정강이 질량이 두 번 들어가 있었다. -> 프레임 질량으로 내림.

고치는 순서:
  1. 질량 0인 프레임 링크, 중복된 end_XX -> 1e-4 kg
  2. 각 관절 위치에 서보 1개씩 점질량으로 추가 (서보 몸체는 부모 링크에 붙는다고 봄).
     관절 축 위에 놓으니 어느 쪽 링크에 붙였는지는 동역학에 거의 영향이 없다.
  3. 남은 질량(배터리, Jetson, 보드, 배선 등)은 base_link에 넣는다.
     base_link의 무게중심은 그대로 두고 관성만 비율로 키운다 (위치를 모르니까).

확인된 값 / 추정값은 아래 표에 표시. 추정값은 실측으로 바꿀 것.
"""
import argparse
import os
import xml.etree.ElementTree as ET

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ---- 실물 값 ----
TOTAL_KG = 3.2  # 제품 페이지 사양. 확인됨 (저울 실측 아님)

# 서보 무게 (g). 판매처 사양 (openelab, robotshop, servodatabase 일치)
SERVO_G = {"HX-35H": 52.0, "HTS-20H": 58.0, "HX-12H": 36.3}
# 서보 몸체 크기 (m), 관성 계산용. HTS-20H는 사양값(54.4x20.0x45.5mm).
# HX-35H, HX-12H는 크기 미확인이라 비슷한 값으로 둠 (관성 영향 작음).
SERVO_BOX = {"HX-35H": (0.040, 0.020, 0.040), "HTS-20H": (0.054, 0.020, 0.0455), "HX-12H": (0.036, 0.018, 0.032)}

LEGS = ["LF", "LM", "LR", "RF", "RM", "RR"]
# 관절 -> 서보 모델. 다리 18개가 35kg 서보라는 건 제품 페이지 문구 기준 (검색 요약으로 확인, 원문 미확인).
SERVO_AT_JOINT = {}
for L in LEGS:
    for j in ("coxa", "femur", "tibla"):
        SERVO_AT_JOINT[f"{j}_{L}_joint"] = "HX-35H"
# 팔 서보 배치는 미확인 (추정). 어깨쪽은 큰 서보, 손목/그리퍼는 작은 서보로 둠.
SERVO_AT_JOINT.update({
    "joint1": "HTS-20H", "joint2": "HTS-20H", "joint3": "HTS-20H",
    "joint4": "HX-12H", "joint5": "HX-12H",
    "r_joint": "HX-12H",  # 그리퍼 서보 1개. l_joint 등은 mimic(같은 서보)이라 추가 안 함
})

FRAME_MASS = 1e-4
DUPLICATE_LINKS = [f"end_{L}" for L in LEGS]  # tibla 메시 복제본
REMAINDER_LINK = "base_link"


def read_inertial(link):
    ine = link.find("inertial")
    if ine is None:
        return None
    o = ine.find("origin")
    rpy = [float(x) for x in o.get("rpy", "0 0 0").split()] if o is not None else [0, 0, 0]
    assert max(abs(x) for x in rpy) < 1e-12, f"{link.get('name')}: inertial rpy != 0 은 처리 안 함"
    c = np.array([float(x) for x in o.get("xyz").split()]) if o is not None else np.zeros(3)
    m = float(ine.find("mass").get("value"))
    a = {k: float(v) for k, v in ine.find("inertia").attrib.items()}
    I = np.array([[a["ixx"], a["ixy"], a["ixz"]], [a["ixy"], a["iyy"], a["iyz"]], [a["ixz"], a["iyz"], a["izz"]]])
    return m, c, I


def write_inertial(link, m, c, I):
    ine = link.find("inertial")
    if ine is None:
        ine = ET.SubElement(link, "inertial")
        ET.SubElement(ine, "origin")
        ET.SubElement(ine, "mass")
        ET.SubElement(ine, "inertia")
    ine.find("origin").set("xyz", " ".join(f"{x:.6g}" for x in c))
    ine.find("origin").set("rpy", "0 0 0")
    ine.find("mass").set("value", f"{m:.6g}")
    inn = ine.find("inertia")
    for k, (i, j) in {"ixx": (0, 0), "ixy": (0, 1), "ixz": (0, 2), "iyy": (1, 1), "iyz": (1, 2), "izz": (2, 2)}.items():
        inn.set(k, f"{I[i, j]:.6g}")


def shift(m, d):
    """질량 m이 d만큼 떨어져 있을 때 평행축 항."""
    return m * (d @ d * np.eye(3) - np.outer(d, d))


def box_inertia(m, size):
    a, b, c = size
    # 서보 방향을 모르니 세 축 평균값으로 등방 처리
    iso = m / 12 * (2 * (a * a + b * b + c * c)) / 3
    return iso * np.eye(3)


def add_point(m, c, I, mp, p, Ip):
    M = m + mp
    cn = (m * c + mp * p) / M
    In = I + shift(m, c - cn) + Ip + shift(mp, p - cn)
    return M, cn, In


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--urdf", default=os.path.join(ROOT, "rospider.urdf"))
    ap.add_argument("--out", default=os.path.join(ROOT, "rospider_mass.urdf"))
    ap.add_argument("--total", type=float, default=TOTAL_KG, help="목표 총질량 kg")
    args = ap.parse_args()

    tree = ET.parse(args.urdf)
    root = tree.getroot()
    links = {l.get("name"): l for l in root.findall("link")}
    joints = {j.get("name"): j for j in root.findall("joint")}
    data = {n: read_inertial(l) for n, l in links.items()}
    total0 = sum(d[0] for d in data.values() if d)

    log = []
    # 1. 프레임 / 중복 링크
    for n, d in list(data.items()):
        if d is None or d[0] == 0 or n in DUPLICATE_LINKS:
            old = d[0] if d else 0.0
            c = d[1] if d else np.zeros(3)
            data[n] = (FRAME_MASS, c, np.eye(3) * 1e-8)
            if old:
                log.append(f"  {n:16s} {old*1000:7.1f} g -> 0 (tibla 복제본)")
    total1 = sum(d[0] for d in data.values())

    # 2. 서보
    servo_sum = 0.0
    for jn, model in SERVO_AT_JOINT.items():
        j = joints[jn]
        parent = j.find("parent").get("link")
        p = np.array([float(x) for x in j.find("origin").get("xyz").split()])
        mp = SERVO_G[model] / 1000
        m, c, I = data[parent]
        data[parent] = add_point(m, c, I, mp, p, box_inertia(mp, SERVO_BOX[model]))
        servo_sum += mp
    total2 = sum(d[0] for d in data.values())

    # 3. 나머지 -> base_link (질량 비율로 관성 스케일, 무게중심 유지)
    rest = args.total - total2
    if rest < 0:
        raise SystemExit(f"서보만 더해도 {total2:.3f}kg 로 목표 {args.total}kg 를 넘는다. 값 확인 필요")
    m, c, I = data[REMAINDER_LINK]
    k = (m + rest) / m
    data[REMAINDER_LINK] = (m * k, c, I * k)

    for n, (m, c, I) in data.items():
        ev = np.linalg.eigvalsh(I)
        assert ev.min() > 0 and ev[0] + ev[1] >= ev[2] * (1 - 1e-6), f"{n}: 관성 텐서가 물리적으로 불가능"
        write_inertial(links[n], m, c, I)

    ET.indent(tree, space="  ")
    tree.write(args.out, encoding="utf-8", xml_declaration=True)

    total = sum(d[0] for d in data.values())
    print(f"원본 합            {total0:.3f} kg")
    print(f"중복/프레임 정리후 {total1:.3f} kg")
    print("\n".join(log))
    print(f"서보 {len(SERVO_AT_JOINT)}개 추가      +{servo_sum:.3f} kg  -> {total2:.3f} kg")
    print(f"나머지 -> {REMAINDER_LINK} +{rest:.3f} kg (배터리, 보드 등 추정)")
    print(f"최종 합            {total:.3f} kg")
    groups = {"몸통(base,leg_center,lidar,imu)": 0, "다리 가동부(coxa,femur,tibla)": 0, "팔+그리퍼+카메라": 0}
    for n, (m, _, _) in data.items():
        if n.startswith(("base", "leg_center", "lidar", "imu")):
            groups["몸통(base,leg_center,lidar,imu)"] += m
        elif n.startswith(("coxa", "femur", "tibla", "end_")):
            groups["다리 가동부(coxa,femur,tibla)"] += m
        else:
            groups["팔+그리퍼+카메라"] += m
    for g, m in groups.items():
        print(f"  {g:34s} {m:.3f} kg")
    print("->", args.out)


if __name__ == "__main__":
    main()
