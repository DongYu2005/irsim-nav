"""【桩】轨迹对比图。负责人：天健。"""
from __future__ import annotations

from pathlib import Path
from typing import Sequence


def plot_trajectories(
    runs_csv: Path | str,
    scene_id: str,
    out_png: Path | str,
    methods: Sequence[str] | None = None,
) -> Path:
    """在同一张图上画出同一个场景里不同方法的轨迹。

    输入
    ----
    runs_csv : results/<exp>/runs.csv。
    scene_id : 要画的场景。场景文件的位置从 results/<exp>/env.json 的 scenes_resolved 里找。
    out_png  : 输出图片路径。
    methods  : 只画这些方法；None 表示画 runs.csv 里这个场景的全部方法。

    输出：out_png。

    要求
    ----
    - 障碍、起点、目标直接用底座画，保证和仿真里的几何一致：

          from matplotlib.figure import Figure
          from nav.scene_io import load_scene, draw_scene
          scene = load_scene(scene_yaml)
          fig = Figure(figsize=(6, 6)); ax = fig.add_subplot(111)
          draw_scene(ax, scene)

    - 轨迹从 results/<exp>/traj/<run_id>_<robot_id>.npz 读 x、y 两列；
    - 每种方法一种颜色，图例里写"方法名（结果）"，例如 "dwa (success, 27.3 m)"；
    - 失败的轨迹在终点处画一个叉，碰撞和超时用不同的标记；
    - 多车场景每辆车一条线，同一方法用同一线型；
    - 图里的文字用英文（中文字体在别人电脑和 CI 上不一定有）。

    命令行（建议）
        python -m analysis.plot_traj results/main/runs.csv --scene u_shape_test_003 --out figs/u3.png
    """
    raise NotImplementedError("plot_trajectories 尚未实现（负责人：天健，见 Issue「作图脚本」）")
