"""RoSpider 장애물 코스 지형 (높이맵). 강화학습 난이도 격자 + 실물 코스 평가용.

[구버전, 2026-11-01] 최종 설계(맵 1/2, 그레이팅 메시, 굴러가는 파이프, 작업대)와 학습 환경은
팀 레포 hiwonder-rospider 의 tasks/obstacle_rl/ 로 옮겼다. 강화학습은 그쪽을 쓸 것.
여기 값(배치 400 간격, 꽉 찬 계단, 고정 파이프)은 옛 설계다.

두 부분:
  1) numpy 만 쓰는 높이맵 함수 (여기서 단독 테스트 가능, 단위 m)
       - 학습용 타일: 로봇이 가운데에서 출발, 어느 방향으로 걸어도 장애물을 만나도록 정사각 고리 배치
           bump_ring / pipes_ring / pit_ring / stairs_up / flat
           difficulty(0~1) 에 따라 높이/깊이/지름이 커짐. 1.0 이 실물보다 조금 높게 잡혀 있음
       - 평가용: real_course() = 실물 코스 그대로 (방지턱 -> 파이프 2개 -> 구덩이 -> 계단)
  2) Isaac Lab 2.3.x 용 sub-terrain 설정 (isaaclab 이 있을 때만 정의됨)
       ROSPIDER_TERRAINS_CFG 를 TerrainImporterCfg(terrain_type="generator", terrain_generator=...) 에 넣으면 됨

실물 치수 (cad/ 생성 스크립트와 같은 값):
  과속방지턱  진행 0.40, 높이 0.08, 사다리꼴 (윗면 0.12)            make_bump_stl.py
  금속 파이프  지름 0.0486, 길이 1.0, 2개, 사이 간격 0.10, 바닥 고정
  구덩이      진행 0.50, 깊이 0.047, 둥근 단면 (테두리 0.005 + 곡면 0.15)  make_pit_stl.py
  계단        단 4개, 디딤 0.15, 높이 0.06 (꼭대기 0.24)

주의 (확인 안 된 것):
  - Isaac Lab 래퍼는 v2.3.1 소스 구조를 기억해서 쓴 것. 이 컨테이너에는 Isaac Lab 이 없어 실행 못 해 봄
  - 파이프는 높이맵이라 아래쪽(바닥과 닿는 오목한 부분)이 수직 벽으로 채워짐. 발이 파이프 밑으로
    들어가는 경우는 못 표현함
  - 표면 무늬(방지턱 바스켓 무늬, 구덩이 요철)는 넣지 않음. 마찰 랜덤화로 대신할 것
"""
import math

import numpy as np

# ---------------- 실물 치수 (m) ----------------
BUMP_LEN, BUMP_H, BUMP_TOP, BUMP_EDGE = 0.40, 0.08, 0.12, 0.003
PIPE_D, PIPE_LEN, PIPE_GAP = 0.0486, 1.0, 0.10
PIT_LEN, PIT_DEPTH, PIT_LIP, PIT_RAMP = 0.50, 0.047, 0.005, 0.15
STAIR_TREAD, STAIR_RISE, STAIR_N = 0.15, 0.06, 4
LANE_W = 1.10


# ---------------- 단면 함수 (s: 장애물 시작점에서 진행 방향 거리, m) ----------------
def bump_section(s, h, length=BUMP_LEN, top=None, edge=BUMP_EDGE):
    """사다리꼴 방지턱. 실물과 같은 비율 (윗면 = 0.3 x length)."""
    top = 0.3 * length if top is None else top
    ramp = (length - top) / 2.0
    d = np.minimum(s, length - s)
    z = np.where(d >= ramp, h, edge + (h - edge) * np.clip(d, 0, None) / ramp)
    return np.where((s < 0) | (s > length), 0.0, z)


def pipes_section(s, d, n=2, gap=PIPE_GAP):
    """바닥에 놓인 원통 n 개의 윗면. s=0 이 첫 파이프 앞쪽 끝."""
    r = d / 2.0
    z = np.zeros_like(s, dtype=float)
    for i in range(n):
        c = r + i * (d + gap)
        dx = s - c
        z = np.maximum(z, np.where(np.abs(dx) < r, r + np.sqrt(np.clip(r * r - dx * dx, 0, None)), 0.0))
    return z


def pipes_span(d, n=2, gap=PIPE_GAP):
    return n * d + (n - 1) * gap


def pit_section(s, depth, length=PIT_LEN, lip=PIT_LIP, ramp=PIT_RAMP):
    """바닥에 묻은 둥근 구덩이 (음수 높이). make_pit_stl.profile 과 같은 모양."""
    d = np.minimum(s, length - s)
    t = np.clip((d - lip) / ramp, 0.0, 1.0)
    z = -depth * np.sqrt(np.clip(1.0 - (1.0 - t) ** 2, 0.0, 1.0))
    z = np.where(d <= lip, 0.0, z)
    return np.where((s < 0) | (s > length), 0.0, z)


def stairs_section(s, rise, n=STAIR_N, tread=STAIR_TREAD, top_extra=0.0):
    """올라가는 계단. s=0 이 첫 단 앞면. 꼭대기 단은 tread + top_extra 만큼 이어지고 그 뒤는 0."""
    k = np.floor(s / tread) + 1
    z = np.clip(k, 0, n) * rise
    end = n * tread + top_extra
    return np.where((s < 0) | (s > end), 0.0, z)


# ---------------- 학습용 타일 (정사각 고리) ----------------
def _grid(size, hs):
    """타일 높이맵 좌표. size=(x, y) m, hs=격자 간격 m. 가운데가 원점."""
    nx, ny = int(size[0] / hs), int(size[1] / hs)
    x = (np.arange(nx) + 0.5) * hs - size[0] / 2
    y = (np.arange(ny) + 0.5) * hs - size[1] / 2
    X, Y = np.meshgrid(x, y, indexing="ij")
    return np.maximum(np.abs(X), np.abs(Y))       # 가운데에서 체비셰프 거리 -> 정사각 고리


def _lerp(rng, difficulty):
    return rng[0] + (rng[1] - rng[0]) * float(np.clip(difficulty, 0, 1))


def bump_ring(difficulty, size, hs, height_range=(0.02, 0.09), start=0.6):
    d = _grid(size, hs)
    return bump_section(d - start, _lerp(height_range, difficulty))


def pipes_ring(difficulty, size, hs, diameter_range=(0.02, 0.055), start=0.6):
    d = _grid(size, hs)
    return pipes_section(d - start, _lerp(diameter_range, difficulty))


def pit_ring(difficulty, size, hs, depth_range=(0.01, 0.055), start=0.55):
    d = _grid(size, hs)
    return pit_section(d - start, _lerp(depth_range, difficulty))


def stairs_up(difficulty, size, hs, rise_range=(0.02, 0.07), start=0.5):
    """가운데가 낮고 바깥으로 갈수록 올라가는 계단 (바깥 평지가 꼭대기 높이)."""
    d = _grid(size, hs)
    rise = _lerp(rise_range, difficulty)
    k = np.clip(np.floor((d - start) / STAIR_TREAD) + 1, 0, STAIR_N)
    return k * rise


def flat(difficulty, size, hs):
    return np.zeros(_grid(size, hs).shape)


TILE_TYPES = {
    "bump": bump_ring,
    "pipes": pipes_ring,
    "pit": pit_ring,
    "stairs": stairs_up,
    "flat": flat,
}


def training_grid(rows=6, types=("flat", "bump", "pipes", "pit", "stairs"), size=(3.0, 3.0), hs=0.01):
    """미리보기용: 행 = 난이도(0..1), 열 = 장애물 종류. 반환 (높이맵, 열 이름)."""
    tiles = []
    for r in range(rows):
        diff = r / max(1, rows - 1)
        tiles.append(np.concatenate([TILE_TYPES[t](diff, size, hs) for t in types], axis=1))
    return np.concatenate(tiles, axis=0), types


# ---------------- 평가용: 실물 코스 ----------------
COURSE_LAYOUT = {
    # 진행 방향 시작 위치 (m). 바닥은 아이소핑크로 0.05 올린 면을 0 으로 봄
    "start": 0.0,
    "bump": 0.40,
    "pipes": 0.40 + BUMP_LEN + 0.40,
    "pit": 0.40 + BUMP_LEN + 0.40 + pipes_span(PIPE_D) + 0.40,
    "stairs": 0.40 + BUMP_LEN + 0.40 + pipes_span(PIPE_D) + 0.40 + PIT_LEN + 0.40,
}
COURSE_LEN = COURSE_LAYOUT["stairs"] + STAIR_N * STAIR_TREAD


def real_course_section(s, top_extra=0.0):
    """코스 진행 방향 단면 (m). 장애물이 가로(1.1m) 전체에 걸쳐 있으므로 가로로는 같음
    (파이프만 1.0m 라 양옆 0.05 가 비지만 여기서는 무시하고 real_course() 에서 처리)."""
    L = COURSE_LAYOUT
    z = bump_section(s - L["bump"], BUMP_H)
    z = z + pipes_section(s - L["pipes"], PIPE_D)
    z = z + pit_section(s - L["pit"], PIT_DEPTH)
    z = z + stairs_section(s - L["stairs"], STAIR_RISE, top_extra=top_extra)
    return z


def real_course(hs=0.005, margin=0.5, top_extra=0.0):
    """실물 코스 높이맵. x=진행(0=출발선), y=가로(코스 가운데 0). 코스 밖은 바닥(0).
    반환 (Z, xs, ys)."""
    xs = np.arange(-margin, COURSE_LEN + top_extra + margin, hs) + hs / 2
    ys = np.arange(-LANE_W / 2 - margin, LANE_W / 2 + margin, hs) + hs / 2
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    inside = np.abs(Y) <= LANE_W / 2
    z_lane = real_course_section(X, top_extra)
    # 파이프는 길이 1.0 이라 양옆 끝 0.05 에는 없음
    L = COURSE_LAYOUT
    in_pipe = (X >= L["pipes"]) & (X <= L["pipes"] + pipes_span(PIPE_D))
    z_lane = np.where(in_pipe & (np.abs(Y) > PIPE_LEN / 2), 0.0, z_lane)
    return np.where(inside, z_lane, 0.0), xs, ys


# ---------------- Isaac Lab 래퍼 (isaaclab 이 있을 때만) ----------------
try:
    from isaaclab.terrains import TerrainGeneratorCfg
    from isaaclab.terrains.height_field.hf_terrains_cfg import HfTerrainBaseCfg
    from isaaclab.terrains.height_field.utils import height_field_to_mesh
    from isaaclab.utils import configclass

    def _wrap(fn):
        @height_field_to_mesh
        def hf(difficulty, cfg):
            z = fn(difficulty, cfg.size, cfg.horizontal_scale, **cfg.params)
            return np.rint(z / cfg.vertical_scale).astype(np.int16)
        hf.__name__ = fn.__name__
        return hf

    @configclass
    class RospiderHfCfg(HfTerrainBaseCfg):
        params: dict = {}

    def _sub(fn, proportion, **params):
        return RospiderHfCfg(function=_wrap(fn), proportion=proportion, params=params,
                             horizontal_scale=0.01, vertical_scale=0.001, slope_threshold=0.75,
                             border_width=0.0)

    ROSPIDER_TERRAINS_CFG = TerrainGeneratorCfg(
        size=(3.0, 3.0),
        border_width=2.0,
        num_rows=10,              # 난이도 단계
        num_cols=10,              # 종류별 비율대로 나눠 가짐
        horizontal_scale=0.01,
        vertical_scale=0.001,
        slope_threshold=0.75,
        use_cache=False,
        curriculum=True,
        sub_terrains={
            "flat": _sub(flat, 0.1),
            "bump": _sub(bump_ring, 0.225),
            "pipes": _sub(pipes_ring, 0.225),
            "pit": _sub(pit_ring, 0.225),
            "stairs": _sub(stairs_up, 0.225),
        },
    )
    def _real_course_hf(difficulty, size, hs):
        """평가용: 실물 코스 1개 (타일 가운데에 코스 가운데를 맞춤). 난이도 무시."""
        nx, ny = int(size[0] / hs), int(size[1] / hs)
        x = (np.arange(nx) + 0.5) * hs - size[0] / 2 + COURSE_LEN / 2   # 진행 방향
        y = (np.arange(ny) + 0.5) * hs - size[1] / 2
        X, Y = np.meshgrid(x, y, indexing="ij")
        z = real_course_section(X)
        L = COURSE_LAYOUT
        in_pipe = (X >= L["pipes"]) & (X <= L["pipes"] + pipes_span(PIPE_D))
        z = np.where(in_pipe & (np.abs(Y) > PIPE_LEN / 2), 0.0, z)
        return np.where(np.abs(Y) <= LANE_W / 2, z, 0.0)

    # 평가용: 실물 코스 하나. 로봇은 x = -COURSE_LEN/2 + 0.2 (출발선) 근처에 놓을 것
    REAL_COURSE_TERRAIN_CFG = TerrainGeneratorCfg(
        size=(4.5, 2.0), border_width=1.0, num_rows=1, num_cols=1,
        horizontal_scale=0.005, vertical_scale=0.001, slope_threshold=0.75,
        use_cache=False, curriculum=False,
        sub_terrains={"real_course": RospiderHfCfg(function=_wrap(_real_course_hf), proportion=1.0, params={},
                                                   horizontal_scale=0.005, vertical_scale=0.001,
                                                   slope_threshold=0.75, border_width=0.0)},
    )
except ImportError:
    ROSPIDER_TERRAINS_CFG = None
    REAL_COURSE_TERRAIN_CFG = None
