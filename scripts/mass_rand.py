"""질량 랜덤화 (domain randomization). Isaac 없이 numpy만 씀.

실물 질량을 정확히 모르니(make_mass_urdf.py의 팔 서보 배치, 배터리 위치 등은 추정) 에피소드마다
질량을 흔들어서 정책이 특정 값에 맞춰지지 않게 한다.

흔드는 것:
  1. 링크별 질량 x U(LINK_SCALE)          : 링크마다 따로. 관성도 같은 비율 (모양은 그대로)
  2. base_link에 U(BASE_ADD_KG) 추가      : 배터리/보드/용접봉 등 몸통 쪽 불확실성
  3. base_link 무게중심 이동 U(BASE_COM_M) : 배터리 위치를 모름. x,y,z 각각
  4. 총질량이 TOTAL_CLAMP 밖이면 전체 스케일로 다시 맞춤

범위는 출발점 (다른 4족/6족 RL 예제에서 흔히 쓰는 크기). 실측이 생기면 좁힐 것.

나중에 Isaac Lab ManagerBasedRLEnv로 옮길 때 같은 범위의 EventTerm:
    from isaaclab.managers import EventTermCfg as EventTerm, SceneEntityCfg
    import isaaclab.envs.mdp as mdp
    link_mass = EventTerm(func=mdp.randomize_rigid_body_mass, mode="startup",
        params={"asset_cfg": SceneEntityCfg("robot", body_names=".*"),
                "mass_distribution_params": (0.85, 1.15), "operation": "scale",
                "recompute_inertia": True})
    base_mass = EventTerm(func=mdp.randomize_rigid_body_mass, mode="startup",
        params={"asset_cfg": SceneEntityCfg("robot", body_names="base_link"),
                "mass_distribution_params": (-0.15, 0.30), "operation": "add"})
    base_com = EventTerm(func=mdp.randomize_rigid_body_com, mode="startup",
        params={"asset_cfg": SceneEntityCfg("robot", body_names="base_link"),
                "com_range": {"x": (-0.02, 0.02), "y": (-0.015, 0.015), "z": (-0.01, 0.01)}})
  (함수 이름/인자는 Isaac Lab 2.3.1 소스에서 다시 확인할 것. 여기서는 미확인)
"""
import numpy as np

LINK_SCALE = (0.85, 1.15)
BASE_ADD_KG = (-0.15, 0.30)       # 용접봉/케이블이 붙으면 무거워지는 쪽이라 + 쪽을 넓게
BASE_COM_M = ((-0.02, 0.02), (-0.015, 0.015), (-0.01, 0.01))
TOTAL_CLAMP = (2.6, 3.8)          # 3.2kg 기준 약 ±20%
MIN_LINK_KG = 1e-4                # 프레임 링크(1e-4kg)는 건드리지 않음


def sample(m0, I0, names, rng, base="base_link"):
    """m0: (N,) kg, I0: (N,9) 관성(행 우선 3x3), names: 링크 이름.
    반환: m (N,), I (N,9), com_offset (3,) base_link 무게중심 이동량(m), info dict"""
    m0 = np.asarray(m0, dtype=np.float64).reshape(-1)
    I0 = np.asarray(I0, dtype=np.float64).reshape(len(m0), -1)
    real = m0 > MIN_LINK_KG * 1.5
    k = np.ones_like(m0)
    k[real] = rng.uniform(*LINK_SCALE, size=int(real.sum()))
    m = m0 * k
    I = I0 * k[:, None]

    ib = names.index(base) if base in names else 0
    add = rng.uniform(*BASE_ADD_KG)
    if m[ib] + add < 0.5 * m0[ib]:
        add = 0.5 * m0[ib] - m[ib]
    I[ib] *= (m[ib] + add) / m[ib]
    m[ib] += add

    tot = m.sum()
    s = np.clip(tot, *TOTAL_CLAMP) / tot
    if s != 1.0:
        m[real] *= s
        I[real] *= s

    com = np.array([rng.uniform(*r) for r in BASE_COM_M])
    info = {"total_kg": float(m.sum()), "base_kg": float(m[ib]), "base_add_kg": float(add),
            "com_dx": float(com[0]), "com_dy": float(com[1]), "com_dz": float(com[2])}
    return m, I, com, info


if __name__ == "__main__":
    # 빠른 확인: rospider_mass.urdf 질량으로 1000번 뽑아서 분포 출력
    import os
    import xml.etree.ElementTree as ET
    root = ET.parse(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "rospider_mass.urdf")).getroot()
    names, m0 = [], []
    for l in root.findall("link"):
        e = l.find("inertial/mass")
        names.append(l.get("name"))
        m0.append(float(e.get("value")) if e is not None else 1e-4)
    m0 = np.array(m0)
    I0 = np.tile(np.eye(3).reshape(1, 9) * 1e-5, (len(m0), 1))
    rng = np.random.default_rng(0)
    tots = [sample(m0, I0, names, rng)[3]["total_kg"] for _ in range(1000)]
    print(f"기준 {m0.sum():.3f} kg -> 랜덤 {np.min(tots):.3f} ~ {np.max(tots):.3f} kg, "
          f"평균 {np.mean(tots):.3f}, 표준편차 {np.std(tots):.3f}")
