"""生成多车场景的随机变体（第三轮），用来做有统计意义的比较。

    python scripts/make_multi_variants.py

7 类场景，每类用不同的种子随机生成多个实例（门宽、走廊长度、车数、起终点位置等都随机）：

    door        一堵墙上一扇门，两边共 2–4 辆车穿门
    corridor    一条长 2–7 m 的窄走廊，两车对向
    corridor3   同上，一边两辆、一边一辆
    circle      4–10 辆车站在圆上对穿，角度和终点带扰动
    cross       两股车流垂直交叉（每股 1–3 辆）
    two_doors   一堵墙上两扇门，4 辆车
    clutter     中间随机放 4–8 个障碍，4–7 辆车对穿

两批，种子不重叠：
- scenes/multi3_dev/（split=tune，每类 3 个，种子 0–2）：第三轮改协议时只看这一批。
- scenes/multi3/（split=test，每类 12 个，种子 100–111）：协议冻结之后才跑，第三轮的结论以这一批为准。

同一个 (类别, 种子) 每次生成的场景完全相同。每个场景都检查过：起终点离障碍和彼此足够远，
每辆车单独走时 A* 能找到路。
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from nav.geometry import ObstacleMap, boundary_shape
from nav.multi.planner import plan_path
from nav.scene_io import make_world_yaml, repo_root, write_scene
from nav.types import ROBOT_RADIUS, WORLD_SIZE

PI = math.pi
GENERATOR = "random:scripts/make_multi_variants.py"
FAMILIES = ("door", "corridor", "corridor3", "circle", "cross", "two_doors", "clutter")
DEV_SEEDS = range(0, 3)
TEST_SEEDS = range(100, 112)


def rect(x, y, length, width, theta=0.0):
    return {"kind": "rectangle", "center": [float(x), float(y)], "length": float(length), "width": float(width), "theta": float(theta)}


def circle(x, y, r):
    return {"kind": "circle", "center": [float(x), float(y)], "radius": float(r)}


def wall_with_doors(doors: list[tuple[float, float]], x: float = 10.0, thick: float = 0.4) -> list[dict]:
    """x 处一堵贯穿场地的竖墙，doors = [(门中心 y, 门宽), ...]，按 y 从小到大。"""
    out, lo = [], 0.0
    for y, w in sorted(doors):
        hi = y - w / 2
        out.append(rect(x, (lo + hi) / 2, thick, hi - lo))
        lo = y + w / 2
    out.append(rect(x, (lo + WORLD_SIZE) / 2, thick, WORLD_SIZE - lo))
    return out


def corridor_walls(length: float, width: float, thick: float = 0.3) -> list[dict]:
    """x = 10 处的墙上开一条沿 x 方向、长 length、内宽 width 的走廊（中心线 y = 10）。"""
    off = width / 2 + thick / 2
    edge = width / 2 + thick
    return [rect(10.0, 10.0 - off, length, thick), rect(10.0, 10.0 + off, length, thick),
            rect(10.0, (10.0 - edge) / 2, 0.4, 10.0 - edge), rect(10.0, (10.0 + edge + WORLD_SIZE) / 2, 0.4, WORLD_SIZE - 10.0 - edge)]


def robot(start_xy, goal_xy) -> dict:
    th = math.atan2(goal_xy[1] - start_xy[1], goal_xy[0] - start_xy[0])      # 起始朝向对着终点
    return {"start": [float(start_xy[0]), float(start_xy[1]), th], "goal": [float(goal_xy[0]), float(goal_xy[1])]}


# ---------------------------------------------------------------------- #
# 各类场景：rng -> (障碍, 车, 说明)
# ---------------------------------------------------------------------- #
def gen_door(rng):
    w, yd = rng.uniform(0.7, 1.0), rng.uniform(6.0, 14.0)
    nl, nr = int(rng.integers(1, 3)), int(rng.integers(1, 3))
    robots = []
    for side, n in ((-1, nl), (1, nr)):
        for _ in range(n):
            s = (10 + side * rng.uniform(2.0, 7.0), np.clip(yd + rng.uniform(-4, 4), 2, 18))
            g = (10 - side * rng.uniform(2.0, 7.0), np.clip(yd + rng.uniform(-4, 4), 2, 18))
            robots.append(robot(s, g))
    return wall_with_doors([(yd, w)]), robots, f"门宽 {w:.2f} m，门在 y = {yd:.1f}，左边 {nl} 辆、右边 {nr} 辆。"


def _corridor(rng, n_left, n_right):
    length, width = rng.uniform(2.0, 7.0), rng.uniform(0.7, 0.9)
    a, b = 10 - length / 2, 10 + length / 2
    robots = []
    for k in range(n_left):
        robots.append(robot((a - rng.uniform(1.0, 3.5) - 1.0 * k, 10 + rng.uniform(-1.5, 1.5)), (b + rng.uniform(1.0, 3.5), 10 + rng.uniform(-2, 2))))
    for k in range(n_right):
        robots.append(robot((b + rng.uniform(1.0, 3.5) + 1.0 * k, 10 + rng.uniform(-1.5, 1.5)), (a - rng.uniform(1.0, 3.5), 10 + rng.uniform(-2, 2))))
    return corridor_walls(length, width), robots, f"走廊长 {length:.2f} m、宽 {width:.2f} m，左边 {n_left} 辆、右边 {n_right} 辆。"


def gen_corridor(rng):
    return _corridor(rng, 1, 1)


def gen_corridor3(rng):
    return _corridor(rng, 2, 1) if rng.random() < 0.5 else _corridor(rng, 1, 2)


def gen_circle(rng):
    n, r0 = int(rng.integers(4, 11)), rng.uniform(5.5, 8.5)
    a0 = rng.uniform(0, 2 * PI)
    robots = []
    for k in range(n):
        a = a0 + 2 * PI * k / n + rng.uniform(-0.12, 0.12)
        s = (10 + r0 * math.cos(a), 10 + r0 * math.sin(a))
        g = (20 - s[0] + rng.uniform(-0.5, 0.5), 20 - s[1] + rng.uniform(-0.5, 0.5))
        robots.append(robot(s, g))
    return [], robots, f"{n} 车对穿，圆半径 {r0:.2f} m，角度和终点带扰动。"


def gen_cross(rng):
    n1, n2 = int(rng.integers(1, 4)), int(rng.integers(1, 4))
    cx, cy = rng.uniform(8.5, 11.5), rng.uniform(8.5, 11.5)
    d1, d2 = rng.choice([-1, 1]), rng.choice([-1, 1])
    robots = []
    for k in range(n1):          # 沿 x 方向走
        y = cy + (k - (n1 - 1) / 2) * 1.2
        x0 = cx - d1 * rng.uniform(5.0, 7.0)
        robots.append(robot((x0, y), (cx + d1 * rng.uniform(5.0, 7.0), y)))
    for k in range(n2):          # 沿 y 方向走
        x = cx + (k - (n2 - 1) / 2) * 1.2
        y0 = cy - d2 * rng.uniform(5.0, 7.0)
        robots.append(robot((x, y0), (x, cy + d2 * rng.uniform(5.0, 7.0))))
    return [], robots, f"两股车流垂直交叉，{n1} 辆 + {n2} 辆。"


def gen_two_doors(rng):
    y1, y2 = rng.uniform(4.0, 8.0), rng.uniform(12.0, 16.0)
    w1, w2 = rng.uniform(0.7, 0.9), rng.uniform(0.7, 0.9)
    robots = []
    for yd in (y1, y2):
        for side in (-1, 1):
            s = (10 + side * rng.uniform(2.5, 6.0), np.clip(yd + rng.uniform(-2.5, 2.5), 2, 18))
            g = (10 - side * rng.uniform(2.5, 6.0), np.clip(rng.uniform(2, 18), 2, 18))
            robots.append(robot(s, g))
    return wall_with_doors([(y1, w1), (y2, w2)]), robots, f"两扇门（y = {y1:.1f}、{y2:.1f}，宽 {w1:.2f}、{w2:.2f} m），4 辆车，终点随机。"


def gen_clutter(rng):
    obs = []
    for _ in range(int(rng.integers(4, 9))):
        x, y = rng.uniform(5.5, 14.5, size=2)
        if rng.random() < 0.5:
            obs.append(circle(x, y, rng.uniform(0.4, 1.0)))
        else:
            obs.append(rect(x, y, rng.uniform(0.6, 2.0), rng.uniform(0.4, 1.2), rng.uniform(0, PI)))
    n, r0, a0 = int(rng.integers(4, 8)), rng.uniform(7.5, 8.8), rng.uniform(0, 2 * PI)
    robots = []
    for k in range(n):
        a = a0 + 2 * PI * k / n + rng.uniform(-0.15, 0.15)
        s = (10 + r0 * math.cos(a), 10 + r0 * math.sin(a))
        robots.append(robot(s, (20 - s[0] + rng.uniform(-0.5, 0.5), 20 - s[1] + rng.uniform(-0.5, 0.5))))
    return obs, robots, f"中间 {len(obs)} 个随机障碍，{n} 车对穿，圆半径 {r0:.2f} m。"


GENERATORS = {name: globals()[f"gen_{name}"] for name in FAMILIES}


# ---------------------------------------------------------------------- #
def valid(obstacles: list[dict], robots: list[dict]) -> bool:
    bounds = (0.0, 0.0, WORLD_SIZE, WORLD_SIZE)
    omap = ObstacleMap([*obstacles, boundary_shape(bounds)], bounds)
    starts = np.array([r["start"][:2] for r in robots])
    goals = np.array([r["goal"] for r in robots])
    pts = np.vstack([starts, goals])
    if (pts < 1.0).any() or (pts > WORLD_SIZE - 1.0).any():
        return False
    if not (omap.distance(pts) > ROBOT_RADIUS + 0.3).all():
        return False
    for p in (starts, goals):
        d = np.hypot(p[:, None, 0] - p[None, :, 0], p[:, None, 1] - p[None, :, 1]) + np.eye(len(p)) * 99
        if d.min() <= 5 * ROBOT_RADIUS:
            return False
    if (np.hypot(*(goals - starts).T) < 4.0).any():         # 每辆车至少要走 4 m
        return False
    return all(plan_path(omap, s, g, ROBOT_RADIUS, margin=0.05, res=0.1) is not None for s, g in zip(starts, goals))


def make(family: str, seed: int):
    rng = np.random.default_rng([FAMILIES.index(family), seed])
    for _ in range(200):
        obstacles, robots, notes = GENERATORS[family](rng)
        if valid(obstacles, robots):
            return obstacles, robots, notes
    raise RuntimeError(f"{family} seed={seed}: 200 次都没有生成出合格的场景")


def main() -> None:
    import argparse

    ap = argparse.ArgumentParser(description="生成多车场景的随机变体")
    ap.add_argument("--only", choices=("dev", "test"), default=None, help="只生成开发集或评测集（默认两批都生成）")
    args = ap.parse_args()
    root = repo_root(Path(__file__)) / "scenes"
    batches = [("multi3_dev", "tune", DEV_SEEDS, "dev"), ("multi3", "test", TEST_SEEDS, "test")]
    for folder, split, seeds, tag in batches:
        if args.only and tag != args.only:
            continue
        for family in FAMILIES:
            for seed in seeds:
                obstacles, robots, notes = make(family, seed)
                scene_id = f"m3_{family}_{seed:03d}"
                world = make_world_yaml(obstacles, robots)
                write_scene(root / folder, scene_id, world, scene_type="multi", split=split, seed=seed, generator=GENERATOR, feasible=True, notes=notes)
                print(f"{folder}/{scene_id}: {len(robots)} 辆车，{len(obstacles)} 个障碍。{notes}")


if __name__ == "__main__":
    main()
