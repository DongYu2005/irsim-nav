"""【桩】场景可行性检查。负责人：浩文。"""
from __future__ import annotations

from pathlib import Path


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
    - astar_length : 膨胀障碍后 A* 路径的长度 [m]，写进 meta.json 的 astar_length，
                     分析时用来算"绕远比例"。不可行时返回 float("inf")。
    多车场景：对每辆车分别检查（其他车不算障碍），全部可行才算可行，长度返回各车的最大值
    （或者约定只支持单车场景，多车时抛 ValueError——实现时选一种并写进这段说明）。

    实现要求
    ----
    - 用 IR-SIM 自带的工具，保证和仿真用的是同一份几何：

          import irsim
          from irsim.lib.path_planners import AStarPlanner
          env = irsim.make(str(Path(scene_path).resolve()), headless=True)
          grid_map = env.get_map(resolution=0.1)
          planner = AStarPlanner(grid_map)
          rx, ry = planner.planning(start_xy, goal_xy, show_animation=False)

      注意：传**绝对路径**；`headless=True`；`show_animation=False`（否则会开窗口）。
    - 膨胀：IR-SIM 的栅格地图本身不带膨胀。可以先把占据栅格膨胀
      ceil((robot_radius + margin) / resolution) 格再交给 A*；或者用
      `nav.scene_io.load_scene(scene_path).obstacles.distance(栅格中心点)` < robot_radius + margin
      来生成占据栅格。两种都可以，在这里写明用的是哪一种。
    - 边界墙也是障碍，要一起膨胀。
    - 路径长度 = A* 返回的折线逐段长度之和。8 连通栅格路径会比真实最短路略长（最多约 8%），
      不需要做平滑，但全组要用同一个实现，保证"绕远比例"可比。
    - 起点或终点本身落在膨胀后的障碍里：直接返回 (False, inf)。
    - 函数必须是确定性的，不能弹窗口。
    """
    raise NotImplementedError("feasibility.check 尚未实现（负责人：浩文，见 Issue「场景生成器和可行性检查」）")
