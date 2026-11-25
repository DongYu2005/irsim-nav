"""场景生成器。负责人：浩文。

    from nav.scenes.generator import generate
    path = generate("u_shape", seed=3, split="test", out_dir=Path("scenes/test"))

批量生成调参集 / 测试集用 `python scripts/make_scenes.py`。
"""
from __future__ import annotations

import math
import subprocess
import tempfile
from pathlib import Path
from typing import Callable

import numpy as np

from nav.geometry import ObstacleMap, boundary_shape
from nav.scene_io import make_world_yaml, repo_root, write_scene
from nav.scenes import feasibility
from nav.types import ROBOT_RADIUS, WORLD_SIZE

SCENE_TYPES = ("random", "u_shape", "narrow")

# 起点 / 终点到障碍表面（含边界墙）的最小距离：车体边缘到障碍至少留 0.5 m
POINT_CLEARANCE = 0.5 + ROBOT_RADIUS
MIN_START_GOAL_DIST = 12.0
MAX_TRIES = 200
FEAS_MARGIN = 0.05          # 可行性检查的安全余量，与 feasibility.check 默认值一致

# 采样结果：(障碍列表, {"start": [x, y, theta], "goal": [x, y]}, meta.json 的 notes)；返回 None 表示重采样
_Sample = tuple[list[dict], dict, str]

# 不同类型用不同的随机流：default_rng([类型编号, seed])，同一个 seed 的三类场景互不相关
_TYPE_CODE = {"random": 1, "u_shape": 2, "narrow": 3}


def generate(scene_type: str, seed: int, split: str, out_dir: Path) -> Path:
    """生成一个单车场景，写出 YAML + meta.json + 预览图，返回 YAML 的路径。

    参数
    ----
    scene_type : "random" | "u_shape" | "narrow"
    seed       : 随机种子。相同的 (scene_type, seed, split) 生成逐字节相同的文件
                 （随机数来自 `np.random.default_rng([类型编号, seed])`，不读全局随机状态，不写时间戳）。
                 meta.json 的 generator 字段带 git 短哈希，所以换了提交再生成，meta.json 会不同。
    split      : "tune" | "test"。种子约定（scripts/make_scenes.py）：test 用 0~999，tune 用 1000 以后。
    out_dir    : 输出目录，一般是 scenes/tune 或 scenes/test。

    返回 <out_dir>/<scene_id>.yaml，scene_id = f"{scene_type}_{split}_{seed:03d}"。

    通用约束
    ----
    - 场地 20 m × 20 m；起点、终点到任何障碍表面（含边界墙）的距离 ≥ 0.7 m（车体边缘留 0.5 m）；
    - 起点到终点的直线距离 ≥ 12 m；起点朝向在 [-π, π) 均匀随机；
    - 生成后调用 `feasibility.check()`，只保留可行的场景；不满足任何一条就用同一个 rng
      继续采样（仍是确定性的），超过 200 次抛 RuntimeError。

    三类场景
    ----
    random（随机障碍）
        - 障碍 8~15 个，每个以 1/2 概率是圆或矩形；圆半径 0.3~1.0 m；矩形边长 0.5~2.0 m，朝向任意；
        - 障碍中心：70% 落在起点—终点连线附近（沿线位置 15%~85%，横向偏移 N(0, 2.5 m)），
          30% 在 [2, 18]² 里均匀分布；中心限制在 [1, 19]² 内；
        - 障碍之间允许重叠；
        - 至少有一个障碍挡住起点—终点直线（按车半径 + 0.05 m 膨胀后与线段相交），否则重采样，
          避免"直线开过去就到了"的平凡场景；
        - 起点在 [1, 4]²，终点在 [16, 19]²。

    u_shape（U 形陷阱）
        - 起点—终点连线方向任意，长度 13~17 m，连线中点在 (10, 10) 附近 ±1.5 m；
        - U 的内部中心在连线上（沿线 45%~60% 处），所以连线一定穿过 U 的内部；
        - U 由三块墙厚 0.3 m 的矩形组成：开口宽（内宽）2~5 m，深（内深）2~4 m，
          开口朝起点、底边朝目标；U 的轴线相对连线方向旋转 ±30°；
        - 另加 0~4 个小圆障碍（半径 0.2~0.5 m），放在 U 的外接矩形（外扩 1 m）之外。

    narrow（狭窄通道）
        - 一堵贯穿场地的直墙，墙厚 0.3~0.5 m，位于场地中线 ±2 m；墙竖直或水平各 1/2；
          起点在墙的哪一侧也随机，起点、终点各自在墙两侧离边界 1.5~4 m 的带里；
        - 墙上一扇门，门宽 0.7~1.2 m，门中心沿墙在 [3, 17] 内均匀，起点、终点不必正对着门；
        - 以 1/2 概率把门换成走廊：两段与主墙垂直、长 1~4 m、厚度同主墙的墙，
          夹出一条宽度等于门宽的通道，通道中点在主墙上。

    门宽 0.7 m 时膨胀后只剩 0.2 m 的可行宽度（0.1 m 栅格上 1~2 格），A* 是否找得到路和栅格对齐有关；
    找不到就重采样，所以最终集合里窄门的比例会略低于均匀分布。
    """
    if scene_type not in SCENE_TYPES:
        raise ValueError(f"scene_type 必须是 {SCENE_TYPES} 之一，收到 {scene_type!r}")
    if split not in ("tune", "test"):
        raise ValueError(f"split 必须是 'tune' 或 'test'，收到 {split!r}")
    seed = int(seed)
    if seed < 0:
        raise ValueError(f"seed 必须是非负整数，收到 {seed}")

    rng = np.random.default_rng([_TYPE_CODE[scene_type], seed])
    sampler = _SAMPLERS[scene_type]
    scene_id = f"{scene_type}_{split}_{seed:03d}"
    out_dir = Path(out_dir)
    bounds = (0.0, 0.0, WORLD_SIZE, WORLD_SIZE)

    with tempfile.TemporaryDirectory(prefix="nav_gen_") as tmp:
        for attempt in range(1, MAX_TRIES + 1):
            sample = sampler(rng)
            if sample is None:
                continue
            obstacles, robot, notes = sample
            if not _points_ok(obstacles, robot, bounds):
                continue
            world = make_world_yaml(obstacles, [robot])
            probe = write_scene(tmp, f"probe_{attempt}", world, scene_type=scene_type, split=split,
                                seed=seed, preview=False)
            ok, length = feasibility.check(probe, robot_radius=ROBOT_RADIUS, margin=FEAS_MARGIN)
            if not ok:
                continue
            return write_scene(
                out_dir, scene_id, world,
                scene_type=scene_type, split=split, seed=seed,
                generator=f"nav.scenes.generator@{_git_short_hash()}",
                feasible=True, astar_length=length, notes=notes,
            )
    raise RuntimeError(f"{scene_id}: 连续 {MAX_TRIES} 次采样都不满足约束或不可行")


# --------------------------------------------------------------------------- #
# 通用工具
# --------------------------------------------------------------------------- #
def _git_short_hash() -> str:
    """git 短哈希；src/ 下有未提交的改动时加 -dirty（只看 src/，生成的场景文件本身不算）。"""
    root = repo_root()
    try:
        out = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=root, capture_output=True, text=True, check=True)
        dirty = subprocess.run(["git", "status", "--porcelain", "--", "src"], cwd=root, capture_output=True, text=True,
                               check=True)
        return (out.stdout.strip() or "unknown") + ("-dirty" if dirty.stdout.strip() else "")
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def _points_ok(obstacles: list[dict], robot: dict, bounds) -> bool:
    """起点、终点在场地内，离障碍表面和边界墙足够远，直线距离够长。"""
    start = np.asarray(robot["start"][:2], dtype=float)
    goal = np.asarray(robot["goal"][:2], dtype=float)
    if np.linalg.norm(goal - start) < MIN_START_GOAL_DIST:
        return False
    omap = ObstacleMap([*obstacles, boundary_shape(bounds)], bounds)
    d = omap.distance(np.stack([start, goal]))
    return bool(np.all(d >= POINT_CLEARANCE))


def _segment_blocked(obstacles: list[dict], a, b, clearance: float, step: float = 0.05) -> bool:
    """线段 a→b 上是否有点离障碍表面不到 clearance（即直线开过去会撞）。"""
    if not obstacles:
        return False
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    n = max(2, int(math.ceil(np.linalg.norm(b - a) / step)) + 1)
    pts = a + np.linspace(0.0, 1.0, n)[:, None] * (b - a)
    omap = ObstacleMap(obstacles, (0.0, 0.0, WORLD_SIZE, WORLD_SIZE))
    return bool(np.any(omap.distance(pts) < clearance))


def _r(x: float) -> float:
    """坐标保留 3 位小数，文件里干净一些（毫米精度足够）。"""
    return round(float(x), 3) + 0.0


def _circle(c, radius) -> dict:
    return {"kind": "circle", "center": [_r(c[0]), _r(c[1])], "radius": _r(radius)}


def _rect(c, length, width, theta=0.0) -> dict:
    return {"kind": "rectangle", "center": [_r(c[0]), _r(c[1])], "length": _r(length), "width": _r(width),
            "theta": _r(theta)}


def _heading(rng: np.random.Generator) -> float:
    return _r(rng.uniform(-math.pi, math.pi))


# --------------------------------------------------------------------------- #
# random
# --------------------------------------------------------------------------- #
def _sample_random(rng: np.random.Generator) -> _Sample | None:
    start = rng.uniform(1.0, 4.0, size=2)
    goal = rng.uniform(16.0, 19.0, size=2)
    robot = {"start": [_r(start[0]), _r(start[1]), _heading(rng)], "goal": [_r(goal[0]), _r(goal[1])]}

    direction = goal - start
    normal = np.array([-direction[1], direction[0]]) / np.linalg.norm(direction)
    n_obs = int(rng.integers(8, 16))
    obstacles: list[dict] = []
    for _ in range(n_obs):
        if rng.random() < 0.7:
            c = start + rng.uniform(0.15, 0.85) * direction + rng.normal(0.0, 2.5) * normal
        else:
            c = rng.uniform(2.0, 18.0, size=2)
        c = np.clip(c, 1.0, 19.0)
        if rng.random() < 0.5:
            obstacles.append(_circle(c, rng.uniform(0.3, 1.0)))
        else:
            obstacles.append(_rect(c, rng.uniform(0.5, 2.0), rng.uniform(0.5, 2.0), rng.uniform(-math.pi, math.pi)))

    if not _segment_blocked(obstacles, start, goal, ROBOT_RADIUS + FEAS_MARGIN):
        return None                                       # 平凡场景，重采样
    notes = f"随机障碍 {n_obs} 个（圆和矩形），起点左下、终点右上，直线路径至少被一个障碍挡住。"
    return obstacles, robot, notes


# --------------------------------------------------------------------------- #
# u_shape
# --------------------------------------------------------------------------- #
def _sample_u_shape(rng: np.random.Generator) -> _Sample | None:
    phi = rng.uniform(-math.pi, math.pi)                  # 起点 → 终点方向
    u = np.array([math.cos(phi), math.sin(phi)])
    length = rng.uniform(13.0, 17.0)
    mid = np.array([10.0, 10.0]) + rng.uniform(-1.5, 1.5, size=2)
    start = mid - 0.5 * length * u
    goal = mid + 0.5 * length * u
    robot = {"start": [_r(start[0]), _r(start[1]), _heading(rng)], "goal": [_r(goal[0]), _r(goal[1])]}

    t = 0.3                                               # 墙厚
    w = rng.uniform(2.0, 5.0)                             # 开口宽（内宽）
    d = rng.uniform(2.0, 4.0)                             # 内深
    rot = rng.uniform(-math.pi / 6, math.pi / 6)
    psi = phi + rot                                       # U 的轴线方向：从开口指向底边
    center = start + rng.uniform(0.45, 0.60) * length * u  # U 内部的中心

    c, s = math.cos(psi), math.sin(psi)

    def world(lx: float, ly: float) -> np.ndarray:
        return center + np.array([c * lx - s * ly, s * lx + c * ly])

    walls = [
        # 底边：局部 x = d/2 + t/2，沿局部 y 方向，长 w + 2t
        _rect(world(d / 2 + t / 2, 0.0), t, w + 2 * t, psi),
        # 两条侧边：局部 y = ±(w/2 + t/2)，沿局部 x 从 -d/2 到 d/2 + t
        _rect(world(t / 2, w / 2 + t / 2), d + t, t, psi),
        _rect(world(t / 2, -(w / 2 + t / 2)), d + t, t, psi),
    ]

    # U 的外接矩形（局部坐标）外扩 1 m，小障碍不放进去
    x_lo, x_hi = -d / 2 - 1.0, d / 2 + t + 1.0
    y_hi = w / 2 + t + 1.0
    extra: list[dict] = []
    n_extra = int(rng.integers(0, 5))
    for _ in range(n_extra):
        for _try in range(50):
            p = rng.uniform(1.0, 19.0, size=2)
            rel = p - center
            lx, ly = c * rel[0] + s * rel[1], -s * rel[0] + c * rel[1]
            if not (x_lo <= lx <= x_hi and -y_hi <= ly <= y_hi):
                extra.append(_circle(p, rng.uniform(0.2, 0.5)))
                break
    notes = (f"U 形陷阱：开口宽 {w:.2f} m，深 {d:.2f} m，墙厚 {t} m，轴线相对起终点连线转 "
             f"{math.degrees(rot):+.1f}°，开口朝起点；另有 {len(extra)} 个小圆障碍。")
    return walls + extra, robot, notes


# --------------------------------------------------------------------------- #
# narrow
# --------------------------------------------------------------------------- #
def _sample_narrow(rng: np.random.Generator) -> _Sample | None:
    vertical = bool(rng.random() < 0.5)                   # 竖墙（x = 常数）还是横墙
    flip = bool(rng.random() < 0.5)                       # 起点在墙的低侧还是高侧
    t = rng.uniform(0.3, 0.5)                             # 墙厚
    pos = rng.uniform(8.0, 12.0)                          # 墙的位置（沿法向）
    door_w = rng.uniform(0.7, 1.2)
    door_c = rng.uniform(3.0, 17.0)                       # 门中心（沿墙）
    corridor = bool(rng.random() < 0.5)
    corr_len = rng.uniform(1.0, 4.0) if corridor else 0.0

    # 先在"竖墙"坐标系里构造：a 是法向坐标（x），b 是沿墙坐标（y）
    lo_len = door_c - door_w / 2                          # 门下方那段墙：b ∈ [0, lo_len]
    hi_len = WORLD_SIZE - (door_c + door_w / 2)           # 门上方那段墙
    parts = [((pos, lo_len / 2), t, lo_len), ((pos, door_c + door_w / 2 + hi_len / 2), t, hi_len)]
    if corridor:
        for sign in (-1.0, 1.0):
            parts.append(((pos, door_c + sign * (door_w / 2 + t / 2)), corr_len, t))

    near = rng.uniform(1.5, 4.0)                          # 起点离"它那一侧"边界的距离
    far = rng.uniform(1.5, 4.0)
    sa, ga = near, WORLD_SIZE - far
    sb, gb = rng.uniform(1.5, 18.5), rng.uniform(1.5, 18.5)
    if flip:
        sa, ga = WORLD_SIZE - sa, WORLD_SIZE - ga

    def to_world(a: float, b: float) -> tuple[float, float]:
        return (a, b) if vertical else (b, a)

    obstacles = []
    for (a, b), len_a, len_b in parts:
        cx, cy = to_world(a, b)
        lx, ly = (len_a, len_b) if vertical else (len_b, len_a)
        obstacles.append(_rect((cx, cy), lx, ly, 0.0))
    s = to_world(sa, sb)
    g = to_world(ga, gb)
    robot = {"start": [_r(s[0]), _r(s[1]), _heading(rng)], "goal": [_r(g[0]), _r(g[1])]}
    kind = f"走廊（长 {corr_len:.2f} m）" if corridor else "门"
    notes = (f"狭窄通道：{'竖' if vertical else '横'}墙在 {'x' if vertical else 'y'} = {pos:.2f}，墙厚 {t:.2f} m，"
             f"{kind}宽 {door_w:.2f} m，中心在 {'y' if vertical else 'x'} = {door_c:.2f}。")
    return obstacles, robot, notes


_SAMPLERS: dict[str, Callable[[np.random.Generator], _Sample | None]] = {
    "random": _sample_random,
    "u_shape": _sample_u_shape,
    "narrow": _sample_narrow,
}
