"""실물용 정책 계산 (numpy 만 씀, 로봇 Python 3.10 에서 돈다). 시뮬(Isaac Lab)과 같은 계산을 다시 구현했다.

- Policy: rsl-rl actor MLP (ELU). 체크포인트에서 export_policy() 로 npz 를 만들어 쓴다.
- ObsBuilder: 정책 관측 280 = 항목 8개 x 최근 4 스텝. 항목마다 따로 쌓고(오래된 것 -> 최신), 처음엔 첫 값으로 채운다.
  순서: 회전 속도 3, 중력 방향 3, 명령 3, 관절 위치(기본자세 차) 18, 관절 속도 18, 직전 행동 22, 박자 sin/cos 2, 방향 오차 1.
  관절 순서는 coxa 6개 (LF LM LR RF RM RR), femur 6개, tibla 6개.
- CPG: cpg_action.TripodCPGAction.process_actions 와 같은 계산. 관절 순서는 다리별 (LF coxa femur tibla, LM ...).
값은 real/logs/sim_trace_3p.npz 로 맞춰 본다 (verify_core.py).
"""

import math

import numpy as np

LEGS = ("LF", "LM", "LR", "RF", "RM", "RR")
TRIPOD_A = ("LF", "RM", "LR")
SIDE_SIGN = {"L": -1.0, "R": 1.0}
GAIT_HZ = 1.2
COXA_AMP, FEMUR_LIFT, TIBIA_LIFT = 0.35, 0.6, 0.3
BASE_SPEED = 0.18
HISTORY = 4

# 관측 관절 순서 (종류별) 와 CPG 관절 순서 (다리별)
OBS_JOINTS = [f"{k}_{leg}" for k in ("coxa", "femur", "tibla") for leg in LEGS]
CPG_JOINTS = [f"{k}_{leg}" for leg in LEGS for k in ("coxa", "femur", "tibla")]
CPG_TO_OBS = [CPG_JOINTS.index(j) for j in OBS_JOINTS]

# 3-p 설정 (sim_trace 로 확인한 값)
CFG_3P = dict(step_dt=0.055, freq_scale=(0.9, 1.3), amp_range=0.3, turn_range=0.25, residual_scale=0.2,
              lift_range=0.5, use_lift=True, use_yaw=True, base_yaw_rate=0.81, stand_gate=0.3,
              heading_stiffness=0.5, wz_limit=0.5)
# 시뮬 기본자세 (관측 관절 순서). 정책의 관절 위치 관측은 이 값과의 차이다
DEFAULT_JPOS = np.array([-0.012, -0.014, -0.024, 0.012, 0.138, 0.024,
                         0.095, 0.096, 0.095, 0.096, 0.036, 0.095,
                         -0.119, -0.119, -0.117, -0.119, -0.072, -0.118])

# 실물 시작 자세 (3-q 기본자세, 관측 관절 순서): coxa 0, femur +0.88, tibla -0.82 (real/MEASURE.md)
REAL_STAND_JPOS = np.array([0.0] * 6 + [0.88] * 6 + [-0.82] * 6)
CFG_3P.update(default=DEFAULT_JPOS, center=False)
# 3-m (50 Hz 학습) 을 실물에서 18 Hz 로 돌릴 때: 3-p 와 같고 걸음 빠르기 범위만 0.5 ~ 1.3 (시뮬에서 3-m 을 decimation 11 로 돌린 것과 같음)
CFG_3M = dict(CFG_3P, freq_scale=(0.5, 1.3))
# 3-q: 3-p 와 같고 기본자세 = 실물 시작 자세, 걸음을 그 자세 중심으로 (cpg center_on_default)
CFG_3Q = dict(CFG_3P, default=REAL_STAND_JPOS, center=True)
# 3-r: 3-q + 옆걸음 (cpg_lateral.py). 디딤 동안 발끝을 몸 옆으로 lateral_half x (vy / 0.18) 만큼 민다.
# lat_gain = 실물 시작 자세에서 발끝을 몸 y 로 1 m 옮기는 관절 변화 (다리별 coxa, femur, tibla). cpg_lateral.lateral_gains 로 구한 값
LAT_GAIN_REAL = np.array([[5.44066, -1.43146, 7.23802], [-0.00966, -1.98552, 10.09711], [-5.46193, -1.36219, 6.96757],
                          [5.44409, 1.42201, -7.23115], [-0.00887, 2.21641, -10.58845], [-5.4565, 1.37169, -6.97539]])
CFG_3R = dict(CFG_3Q, lateral_half=0.04, lat_gain=LAT_GAIN_REAL)
# 3-s: 3-r 에서 제자리 돌기 기본 세기만 키움 (base_yaw_rate 0.81 -> 0.5)
CFG_3S = dict(CFG_3R, base_yaw_rate=0.5)
CFGS = {"3p": CFG_3P, "3m": CFG_3M, "3q": CFG_3Q, "3r": CFG_3R, "3s": CFG_3S}


def export_policy(ckpt_path, out_path):
    """rsl-rl 체크포인트 -> npz (w0, b0, ...). 노트북(torch 있음)에서 한 번."""
    import torch  # noqa: PLC0415

    sd = torch.load(ckpt_path, map_location="cpu", weights_only=False)["model_state_dict"]
    keys = sorted({k.split(".")[1] for k in sd if k.startswith("actor.") and k.endswith(".weight")}, key=int)
    arrs = {}
    for i, k in enumerate(keys):
        arrs[f"w{i}"] = sd[f"actor.{k}.weight"].numpy()
        arrs[f"b{i}"] = sd[f"actor.{k}.bias"].numpy()
    np.savez(out_path, n_layers=len(keys), **arrs)


class Policy:
    def __init__(self, path):
        d = np.load(path)
        self.n = int(d["n_layers"])
        self.W = [d[f"w{i}"].astype(np.float32) for i in range(self.n)]
        self.b = [d[f"b{i}"].astype(np.float32) for i in range(self.n)]

    def __call__(self, x):
        h = np.asarray(x, dtype=np.float32)
        for i in range(self.n):
            h = h @ self.W[i].T + self.b[i]
            if i < self.n - 1:
                h = np.where(h > 0, h, np.expm1(np.minimum(h, 0.0)))
        return h.astype(np.float64)


class ObsBuilder:
    KEYS = ("angv", "grav", "cmd", "jpos", "jvel", "act", "clock", "heading")

    def __init__(self, default_jpos=DEFAULT_JPOS):
        self.default = np.asarray(default_jpos, dtype=np.float64)
        self.hist = {k: [] for k in self.KEYS}

    def build(self, angv, grav, cmd, jpos, jvel, last_act, phase, heading_err):
        """jpos / jvel 은 관측 관절 순서 (rad, rad/s). phase 0 ~ 1."""
        ph = 2 * math.pi * phase
        cur = dict(angv=angv, grav=grav, cmd=cmd, jpos=np.asarray(jpos) - self.default, jvel=jvel,
                   act=last_act, clock=np.array([math.sin(ph), math.cos(ph)]), heading=np.array([heading_err]))
        for k in self.KEYS:
            v = np.asarray(cur[k], dtype=np.float64).copy()
            h = self.hist[k]
            if not h:
                h.extend([v.copy() for _ in range(HISTORY)])
            else:
                h.append(v); h.pop(0)
        return np.concatenate([np.concatenate(self.hist[k]) for k in self.KEYS])


class CPG:
    """cpg_action.TripodCPGAction 과 같은 계산. 목표는 CPG 관절 순서(다리별)."""

    def __init__(self, cfg=CFG_3P, default_jpos=None, start_phase=0.0):
        default_jpos = cfg.get("default", DEFAULT_JPOS) if default_jpos is None else default_jpos
        self.c = cfg
        self.dt = cfg["step_dt"]
        self.alpha = 1.0 - (1.0 - 0.25) ** (60.0 * self.dt)
        self.phase = start_phase
        self.q = np.asarray(default_jpos)[CPG_TO_OBS_INV]          # 저역통과 걸음 목표 (다리별)
        self.center = np.asarray(default_jpos)[CPG_TO_OBS_INV] if cfg.get("center") else 0.0
        self.is_left = np.array([leg[0] == "L" for leg in LEGS])
        self.is_a = np.array([leg in TRIPOD_A for leg in LEGS])
        self.side = np.array([SIDE_SIGN[leg[0]] for leg in LEGS])

    def step(self, action, cmd):
        """action 22 (정책 원래 출력), cmd (vx, vy, wz). 관절 목표 18 (다리별) 을 돌려주고 박자를 한 스텝 진행."""
        c = self.c
        a = np.clip(action, -1.0, 1.0)
        base_amp = float(np.clip(cmd[0] / BASE_SPEED, 0.0, 1.2))
        lateral = "lat_gain" in c
        lat = float(np.clip(cmd[1] / BASE_SPEED, -1.0, 1.0)) if lateral else 0.0
        amp = base_amp * (1.0 + c["amp_range"] * a[0])
        fmin, fmax = c["freq_scale"]
        hz = GAIT_HZ * ((fmin + fmax) / 2 + (fmax - fmin) / 2 * a[1])
        turn = c["turn_range"] * a[2]
        k_lift = (1.0 + c["lift_range"] * a[3]) if c["use_lift"] else 1.0
        if c["use_yaw"]:
            yaw = float(np.clip(cmd[2] / c["base_yaw_rate"], -1.0, 1.0))
            act = float(np.clip((base_amp + abs(yaw) + abs(lat)) / c["stand_gate"], 0.0, 1.0))
        else:
            yaw, act = 0.0, 1.0
        res = a[3 + int(c["use_lift"]):]
        self.phase = (self.phase + hz * self.dt) % 1.0
        p = (self.phase + np.where(self.is_a, 0.0, 0.5)) % 1.0
        swing = p < 0.5
        u = np.where(swing, p / 0.5, (p - 0.5) / 0.5)
        frac = np.where(swing, -np.cos(math.pi * u), np.cos(math.pi * u))
        lift = np.where(swing, np.sin(math.pi * u), 0.0)
        side_k = np.where(self.is_left, 1.0 + turn, 1.0 - turn)
        side_amp = np.clip(amp * side_k + np.where(self.is_left, -1.0, 1.0) * yaw, -2.0, 2.0)
        coxa = self.side * COXA_AMP * side_amp * frac
        femur = FEMUR_LIFT * lift * k_lift * act
        tibla = TIBIA_LIFT * lift * k_lift * act
        gait = np.stack([coxa, femur, tibla], axis=-1)
        if lateral:   # 옆걸음 (3-r): 발끝 y 를 관절로
            gait = gait + (c["lateral_half"] * lat * frac)[:, None] * c["lat_gain"]
        gait = gait.reshape(18) + self.center
        self.q = self.q + self.alpha * (gait - self.q)
        return self.q + c["residual_scale"] * res


CPG_TO_OBS_INV = [OBS_JOINTS.index(j) for j in CPG_JOINTS]   # 관측 순서 배열 -> 다리별 순서


def heading_wz(heading_err, cfg=CFG_3P):
    """직진 명령의 회전 속도: 방향 오차 P 제어 (Isaac Lab UniformVelocityCommand 와 같음)."""
    return float(np.clip(cfg["heading_stiffness"] * heading_err, -cfg["wz_limit"], cfg["wz_limit"]))
