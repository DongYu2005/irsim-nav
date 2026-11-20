"""生成 scenes/sample/ 下的 5 个手写样例场景（任务书 6.6）。

    python scripts/make_sample_scenes.py

障碍坐标都是手写的，没有随机数；重复运行得到完全相同的文件。
正式的调参集 / 测试集由 nav.scenes.generator 生成（浩文负责），不走这个脚本。
"""
from __future__ import annotations

import heapq
import math
from pathlib import Path

import numpy as np

from nav.geometry import ObstacleMap, boundary_shape
from nav.scene_io import make_world_yaml, repo_root, write_scene
from nav.types import ROBOT_RADIUS, WORLD_SIZE

GENERATOR = "handwritten:scripts/make_sample_scenes.py"
PI = math.pi


def circle(x, y, r):
    return {"kind": "circle", "center": [x, y], "radius": r}


def rect(x, y, length, width, theta=0.0):
    return {"kind": "rectangle", "center": [x, y], "length": length, "width": width, "theta": theta}


def reference_length(obstacles, start, goal, margin=0.05, res=0.1) -> float:
    """样例场景用的参考路径长度：障碍按"车半径 + 余量"膨胀后，在 0.1 m 栅格上做 8 连通 A*。

    只是为了让样例数据的 astar_length 有值。正式场景用 nav.scenes.feasibility.check
    （基于 IR-SIM 的 get_map + AStarPlanner），那个实现好之后请复核这里的数。
    """
    bounds = (0.0, 0.0, WORLD_SIZE, WORLD_SIZE)
    omap = ObstacleMap([*obstacles, boundary_shape(bounds)], bounds)
    n = int(round(WORLD_SIZE / res))
    centers = (np.arange(n) + 0.5) * res
    gx, gy = np.meshgrid(centers, centers, indexing="ij")
    free = (omap.distance(np.stack([gx.ravel(), gy.ravel()], axis=1)) >= ROBOT_RADIUS + margin).reshape(n, n)

    def cell(p):
        return (min(n - 1, max(0, int(p[0] / res))), min(n - 1, max(0, int(p[1] / res))))

    s, g = cell(start), cell(goal)
    if not (free[s] and free[g]):
        raise ValueError("起点或终点落在膨胀后的障碍里")
    moves = [(dx, dy, math.hypot(dx, dy) * res) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if (dx, dy) != (0, 0)]
    best = {s: 0.0}
    heap = [(math.hypot(s[0] - g[0], s[1] - g[1]) * res, 0.0, s)]
    while heap:
        _, cost, cur = heapq.heappop(heap)
        if cur == g:
            return cost
        if cost > best.get(cur, math.inf):
            continue
        for dx, dy, step in moves:
            nxt = (cur[0] + dx, cur[1] + dy)
            if not (0 <= nxt[0] < n and 0 <= nxt[1] < n) or not free[nxt]:
                continue
            nc = cost + step
            if nc < best.get(nxt, math.inf):
                best[nxt] = nc
                heapq.heappush(heap, (nc + math.hypot(nxt[0] - g[0], nxt[1] - g[1]) * res, nc, nxt))
    raise ValueError("不可行：膨胀后起点到终点没有路径")


def build() -> list[dict]:
    scenes = []

    # 1. random_demo：9 个圆 / 矩形障碍，起点左下、终点右上
    scenes.append(dict(
        scene_id="random_demo", scene_type="random",
        obstacles=[
            circle(5.0, 5.0, 0.8),
            rect(8.0, 10.0, 2.0, 1.0, 0.4),
            circle(10.0, 7.0, 0.7),
            rect(12.0, 12.0, 1.5, 1.5, 0.8),
            circle(14.0, 9.0, 0.6),
            circle(9.0, 14.0, 0.9),
            rect(15.0, 15.5, 2.5, 0.6, -0.6),
            circle(6.0, 12.0, 0.6),
            rect(13.0, 4.5, 1.2, 2.0, 0.0),
        ],
        robots=[{"start": [2.0, 2.0, 0.0], "goal": [18.0, 18.0]}],
        notes="手写的随机障碍样例：9 个圆 / 矩形障碍。",
    ))

    # 2. u_shape_demo：U 形开口朝向起点（背对目标），目标在 U 的后方
    scenes.append(dict(
        scene_id="u_shape_demo", scene_type="u_shape",
        obstacles=[
            rect(11.15, 10.0, 0.3, 5.0),    # U 的底：x ∈ [11.0, 11.3]，y ∈ [7.5, 12.5]
            rect(9.5, 12.35, 3.0, 0.3),     # 上臂：x ∈ [8.0, 11.0]
            rect(9.5, 7.65, 3.0, 0.3),      # 下臂
        ],
        robots=[{"start": [3.0, 10.0, 0.0], "goal": [17.0, 10.0]}],
        notes="U 形陷阱：开口朝 -x（朝向起点），内部宽 4.4 m、深 3 m，目标在 U 的正后方。",
    ))

    # 3. narrow_demo：一堵墙中间开一扇宽 0.8 m 的门
    door_wall = [
        rect(10.0, 4.8, 0.4, 9.6),          # 下半堵墙：y ∈ [0, 9.6]
        rect(10.0, 15.2, 0.4, 9.6),         # 上半堵墙：y ∈ [10.4, 20]
    ]
    scenes.append(dict(
        scene_id="narrow_demo", scene_type="narrow",
        obstacles=door_wall,
        robots=[{"start": [3.0, 8.0, 0.0], "goal": [17.0, 12.0]}],
        notes="x = 10 处一堵厚 0.4 m 的墙，门在 y ∈ [9.6, 10.4]，宽 0.8 m。",
    ))

    # 4. multi_door_swap：两辆车在门的两侧互换位置
    scenes.append(dict(
        scene_id="multi_door_swap", scene_type="multi",
        obstacles=door_wall,
        robots=[
            {"start": [7.0, 10.0, 0.0], "goal": [13.0, 10.0]},
            {"start": [13.0, 10.0, PI], "goal": [7.0, 10.0]},
        ],
        notes="两车隔着宽 0.8 m 的门互换位置，门一次只能过一辆车。",
    ))

    # 5. multi_circle4：四辆车站在半径 6 m 的圆上，各自开往正对面的点
    scenes.append(dict(
        scene_id="multi_circle4", scene_type="multi",
        obstacles=[],
        robots=[
            {"start": [16.0, 10.0, PI], "goal": [4.0, 10.0]},
            {"start": [10.0, 16.0, -PI / 2], "goal": [10.0, 4.0]},
            {"start": [4.0, 10.0, 0.0], "goal": [16.0, 10.0]},
            {"start": [10.0, 4.0, PI / 2], "goal": [10.0, 16.0]},
        ],
        notes="四车对穿：站在圆心 (10, 10)、半径 6 m 的圆上，目标是正对面的点。",
    ))
    return scenes


def main() -> None:
    out_dir = repo_root(Path(__file__)) / "scenes" / "sample"
    for sc in build():
        world = make_world_yaml(sc["obstacles"], sc["robots"])
        astar = None
        notes = sc["notes"]
        if len(sc["robots"]) == 1:
            r = sc["robots"][0]
            astar = reference_length(sc["obstacles"], r["start"][:2], r["goal"])
            notes += " astar_length 由本脚本的简易栅格 A* 给出，待 feasibility.check 实现后复核。"
        path = write_scene(
            out_dir, sc["scene_id"], world,
            scene_type=sc["scene_type"], split="sample", seed=0,
            generator=GENERATOR, feasible=True, astar_length=astar, notes=notes,
        )
        print(f"{path.name}: {len(sc['obstacles'])} 个障碍，{len(sc['robots'])} 辆车，astar_length={astar}")


if __name__ == "__main__":
    main()
