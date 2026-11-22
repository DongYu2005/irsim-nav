"""场景可行性检查。负责人：浩文。"""
from __future__ import annotations

import contextlib
import io
import math
from pathlib import Path

import numpy as np
import shapely

RESOLUTION = 0.1


def check(scene_path: Path | str, robot_radius: float = 0.2, margin: float = 0.05) -> tuple[bool, float]:
    """检查一个场景是否可行，并给出参考路径长度。

    参数
    ----
    scene_path   : 世界 YAML 的路径。
    robot_radius : 车半径 [m]。
    margin       : 安全余量 [m]。障碍按 robot_radius + margin 膨胀后再搜路。

    返回
    ----
    (feasible, astar_length)
    - feasible     : 膨胀后起点到终点是否存在路径；
    - astar_length : 膨胀障碍后 A* 路径的长度 [m]，写进 meta.json 的 astar_length。不可行时为 float("inf")。
    多车场景：对每辆车分别检查（其他车不算障碍），全部可行才算可行，长度返回各车的最大值。

    实现（全组共用这一份，保证"绕远比例"可比）
    ----
    1. 几何：`irsim.make(绝对路径, headless=True)` 后取 `env.get_map(resolution=0.1).obstacle_list`，
       即 IR-SIM 仿真里用的同一份 shapely 几何（圆是 64 边形，含边界墙）。
    2. 膨胀：在 IR-SIM A* 的栅格点 (i·0.1, j·0.1) 上算到障碍几何的距离，
       距离 < robot_radius + margin 的点算占据（等价于把障碍按这个半径膨胀，比"膨胀 ceil(r/res) 格"精确）。
    3. 搜索：`irsim.lib.path_planners.AStarPlanner`（8 连通），只把它逐格做 shapely 碰撞的
       `check_node` 换成查第 2 步的占据表；它的打印被吞掉。上游实现在搜不到路时不报错、
       只返回目标一个点，这里据此判为不可行。
    4. 起点或终点本身离障碍不到 robot_radius + margin：直接返回 (False, inf)。
    5. 长度 = A* 返回的折线（栅格点）逐段长度之和，不做平滑；8 连通会比真实最短路略长（最多约 8%）。

    确定性，不开窗口。单个场景约 0.5~3 s（主要是 IR-SIM A* 的开集线性扫描）。
    """
    import irsim
    from irsim.lib.path_planners import AStarPlanner

    from nav.scene_io import load_world, robots_from_world

    scene_path = Path(scene_path).resolve()
    robots = robots_from_world(load_world(scene_path))
    inflate = robot_radius + margin

    with contextlib.redirect_stdout(io.StringIO()):
        env = irsim.make(str(scene_path), headless=True, display=False)
    try:
        grid_map = env.get_map(resolution=RESOLUTION)
        geoms = [g for g in (getattr(o, "geometry", o) for o in grid_map.obstacle_list) if g is not None]
        union = shapely.union_all(geoms) if geoms else None

        class _InflatedAStar(AStarPlanner):
            def __init__(self, env_map):
                super().__init__(env_map)
                xs = self.origin_x + np.arange(self.x_width) * self.resolution
                ys = self.origin_y + np.arange(self.y_width) * self.resolution
                gx, gy = np.meshgrid(xs, ys, indexing="ij")
                if union is None:
                    self.blocked = np.zeros(gx.shape, dtype=bool)
                else:
                    d = shapely.distance(union, shapely.points(gx.ravel(), gy.ravel()))
                    self.blocked = (d < inflate).reshape(gx.shape)

            def check_node(self, x: float, y: float) -> bool:
                return bool(self.blocked[self.calc_xy_index(x, self.origin_x), self.calc_xy_index(y, self.origin_y)])

        planner = _InflatedAStar(grid_map)

        lengths = []
        for r in robots:
            start, goal = np.array(r.start[:2]), np.array(r.goal[:2])
            if union is not None:
                d = shapely.distance(union, shapely.points(np.stack([start, goal])))
                if np.any(d < inflate):
                    return False, float("inf")
            with contextlib.redirect_stdout(io.StringIO()):
                path = np.asarray(planner.planning(start, goal, show_animation=False), dtype=float)
            same_cell = all(
                planner.calc_xy_index(float(s), o) == planner.calc_xy_index(float(g), o)
                for s, g, o in ((start[0], goal[0], planner.origin_x), (start[1], goal[1], planner.origin_y))
            )
            if path.shape[1] < 2 and not same_cell:
                return False, float("inf")              # 上游 A* 开集耗尽时只返回目标点
            seg = np.diff(path, axis=1)
            lengths.append(float(np.sum(np.hypot(seg[0], seg[1]))))
    finally:
        with contextlib.suppress(Exception), contextlib.redirect_stdout(io.StringIO()):
            env.end(0)
    length = max(lengths)
    return True, length if math.isfinite(length) else float("inf")
