"""生成 scenes/multi/ 下的多车评测场景（手写坐标，没有随机数，重复运行结果相同）。

    python scripts/make_multi_scenes.py

两批场景，都只用来评测，split=test：
- scenes/multi/（mr_*，13 个）：第一轮协议定下来之后生成。其中 mr_corridor2m、mr_corridor4m、mr_circle8
  三个在第二轮被当成了开发场景（针对它们加了预约延伸和主动让路）。
- scenes/multi2/（m2_*，10 个）：第二轮的改动冻结之后生成，第二轮的结论以这一批为准。
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from nav.geometry import ObstacleMap, boundary_shape
from nav.scene_io import make_world_yaml, repo_root, write_scene
from nav.types import ROBOT_RADIUS, WORLD_SIZE

PI = math.pi
GENERATOR = "handwritten:scripts/make_multi_scenes.py"


def rect(x, y, length, width, theta=0.0):
    return {"kind": "rectangle", "center": [x, y], "length": length, "width": width, "theta": theta}


def circle(x, y, r):
    return {"kind": "circle", "center": [x, y], "radius": r}


def door_wall(width: float, x: float = 10.0, y: float = 10.0, thick: float = 0.4) -> list[dict]:
    """x 处一堵贯穿场地的墙，门以 y 为中心、宽 width。"""
    lo, hi = y - width / 2, y + width / 2
    return [rect(x, lo / 2, thick, lo), rect(x, (hi + WORLD_SIZE) / 2, thick, WORLD_SIZE - hi)]


def corridor(length: float, width: float = 0.8, thick: float = 0.3) -> list[dict]:
    """在 x = 10 的墙上开一条沿 x 方向、长 length、内宽 width 的走廊（中心线 y = 10）。"""
    off = width / 2 + thick / 2
    walls = [rect(10.0, 10.0 - off, length, thick), rect(10.0, 10.0 + off, length, thick)]
    edge = width / 2 + thick
    return walls + [rect(10.0, (10.0 - edge) / 2, 0.4, 10.0 - edge), rect(10.0, (10.0 + edge + WORLD_SIZE) / 2, 0.4, WORLD_SIZE - 10.0 - edge)]


def ring(n: int, radius: float) -> list[dict]:
    """n 辆车均匀站在以 (10, 10) 为圆心的圆上，各自开往正对面的点。"""
    out = []
    for k in range(n):
        a = 2 * PI * k / n
        x, y = 10 + radius * math.cos(a), 10 + radius * math.sin(a)
        out.append({"start": [x, y, math.atan2(10 - y, 10 - x)], "goal": [20 - x, 20 - y]})
    return out


def swap(a, b):
    """两辆车互换位置，起始朝向都对着对方。"""
    th = math.atan2(b[1] - a[1], b[0] - a[0])
    return [{"start": [a[0], a[1], th], "goal": list(b)}, {"start": [b[0], b[1], th + PI if th <= 0 else th - PI], "goal": list(a)}]


CLUTTER = [circle(7.0, 7.0, 0.8), rect(13.0, 13.0, 1.6, 1.6, 0.6), circle(13.0, 7.0, 0.7), rect(7.0, 13.0, 2.0, 0.8, -0.5), circle(10.0, 10.0, 0.6)]

SCENES = [
    ("mr_headon2", [], swap((4, 10), (16, 10)), "空旷场地，两车迎面互换。"),
    ("mr_cross2", [], [{"start": [4, 10, 0], "goal": [16, 10]}, {"start": [10, 4, PI / 2], "goal": [10, 16]}], "空旷场地，两车垂直交叉。"),
    ("mr_circle6", [], ring(6, 6.0), "六车对穿，圆半径 6 m。"),
    ("mr_circle8", [], ring(8, 7.0), "八车对穿，圆半径 7 m。"),
    ("mr_door_swap", door_wall(0.8), swap((6, 10), (14, 10)), "宽 0.8 m 的门，两车正对着门互换。"),
    ("mr_door_diag", door_wall(0.8), [{"start": [5, 7, 0], "goal": [15, 13]}, {"start": [15, 7, PI], "goal": [5, 13]}], "宽 0.8 m 的门，两车斜着穿过。"),
    ("mr_door_asym", door_wall(0.8), [{"start": [8, 10, 0], "goal": [15, 10]}, {"start": [17, 10, PI], "goal": [4, 10]}], "宽 0.8 m 的门，一辆离门 2 m，一辆离门 7 m。"),
    ("mr_door_wide", door_wall(1.2), swap((6, 10), (14, 10)), "宽 1.2 m 的门，两车互换。"),
    ("mr_door_queue3", door_wall(0.8), [{"start": [6, 10, 0], "goal": [15, 11]}, {"start": [4, 10, 0], "goal": [15, 9]}, {"start": [14, 10, PI], "goal": [5, 10]}], "宽 0.8 m 的门，左边两辆、右边一辆。"),
    ("mr_door_swap4", door_wall(0.8), swap((6, 9), (14, 9)) + swap((6, 11), (14, 11)), "宽 0.8 m 的门，两边各两辆，两两互换。"),
    ("mr_corridor2m", corridor(2.0), swap((5, 10), (15, 10)), "长 2 m、宽 0.8 m 的走廊，两车对向。"),
    ("mr_corridor4m", corridor(4.0), swap((5, 10), (15, 10)), "长 4 m、宽 0.8 m 的走廊，两车对向。走廊比预约距离（2.5 m）长。"),
    ("mr_clutter4", CLUTTER, swap((3, 3), (17, 17)) + swap((3, 17), (17, 3)), "五个障碍，四车从四个角对角互换。"),
]


TWO_DOORS = [rect(10.0, 2.8, 0.4, 5.6), rect(10.0, 10.0, 0.4, 7.2), rect(10.0, 17.2, 0.4, 5.6)]     # 门在 y = 6 和 y = 14

SCENES2 = [
    ("m2_corridor3m", corridor(3.0), swap((5, 10), (15, 10)), "长 3 m、宽 0.8 m 的走廊，两车对向。"),
    ("m2_corridor6m", corridor(6.0), swap((4, 10), (16, 10)), "长 6 m、宽 0.8 m 的走廊，两车对向。"),
    ("m2_corridor3m_3", corridor(3.0), [{"start": [5, 10, 0], "goal": [15, 11]}, {"start": [3, 10, 0], "goal": [15, 9]}, {"start": [15, 10, PI], "goal": [5, 10]}], "长 3 m 的走廊，左边两辆、右边一辆。"),
    ("m2_circle5", [], ring(5, 6.0), "五车对穿，圆半径 6 m。"),
    ("m2_circle7", [], ring(7, 6.5), "七车对穿，圆半径 6.5 m。"),
    ("m2_circle10", [], ring(10, 7.5), "十车对穿，圆半径 7.5 m。"),
    ("m2_door_offset", door_wall(0.8, y=13.0), swap((6, 8), (14, 8)), "宽 0.8 m 的门在 y = 13，两车从 y = 8 出发互换，都要绕到门口。"),
    ("m2_two_doors", TWO_DOORS, swap((6, 6), (14, 6)) + swap((6, 14), (14, 14)), "一堵墙上两扇宽 0.8 m 的门，每扇门前各有两车互换。"),
    ("m2_cross4", [], [{"start": [4, 8, 0], "goal": [16, 8]}, {"start": [16, 12, PI], "goal": [4, 12]}, {"start": [8, 4, PI / 2], "goal": [8, 16]}, {"start": [12, 16, -PI / 2], "goal": [12, 4]}], "空旷场地，四车两两交叉（井字形）。"),
    ("m2_clutter6", CLUTTER, ring(6, 7.5), "五个障碍，六车对穿，圆半径 7.5 m。"),
]


def check(scene_id: str, obstacles: list[dict], robots: list[dict]) -> None:
    bounds = (0.0, 0.0, WORLD_SIZE, WORLD_SIZE)
    omap = ObstacleMap([*obstacles, boundary_shape(bounds)], bounds)
    starts = np.array([r["start"][:2] for r in robots], dtype=float)
    goals = np.array([r["goal"] for r in robots], dtype=float)
    assert (omap.distance(np.vstack([starts, goals])) > ROBOT_RADIUS + 0.3).all(), f"{scene_id}: 起点或终点离障碍太近"
    for pts, what in ((starts, "起点"), (goals, "终点")):
        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                assert np.linalg.norm(pts[i] - pts[j]) > 4 * ROBOT_RADIUS, f"{scene_id}: {what} {i} 和 {j} 太近"


def main() -> None:
    root = repo_root(Path(__file__)) / "scenes"
    for folder, scenes in (("multi", SCENES), ("multi2", SCENES2)):
        for scene_id, obstacles, robots, notes in scenes:
            check(scene_id, obstacles, robots)
            world = make_world_yaml(obstacles, robots)
            write_scene(root / folder, scene_id, world, scene_type="multi", split="test", seed=0, generator=GENERATOR, feasible=True, notes=notes)
            print(f"{folder}/{scene_id}: {len(robots)} 辆车，{len(obstacles)} 个障碍")


if __name__ == "__main__":
    main()
