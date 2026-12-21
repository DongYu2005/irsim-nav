"""轨迹对比图。负责人：天健。"""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path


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
    import json

    import numpy as np
    import pandas as pd
    from matplotlib.figure import Figure

    from nav.scene_io import draw_scene, load_scene

    base = Path(runs_csv).resolve().parent
    files = json.loads((base / "env.json").read_text(encoding="utf-8"))[
        "scenes_resolved"
    ]
    rel = next(
        Path(f.replace(chr(92), "/"))
        for f in files
        if Path(f.replace(chr(92), "/")).stem == scene_id
    )
    scene = load_scene(
        next(
            root / rel
            for root in (base, *base.parents, Path(__file__).resolve().parents[1])
            if (root / rel).is_file()
        )
    )
    df = pd.read_csv(runs_csv, dtype={"git_commit": str}, encoding="utf-8")
    df = df[df.scene_id.eq(scene_id)]
    if methods is not None:
        df = df[df.method.isin(methods)]
    if df.empty:
        raise ValueError(scene_id)
    fig = Figure(figsize=(6.6, 6.9), layout="constrained")
    ax = fig.subplots()
    draw_scene(ax, scene)
    ax.set_title(scene_id)
    for i, (name, g) in enumerate(df.groupby("method")):
        color = ["#BB4D12", "#235CB0", "#008578", "#7646a3"][i % 4]
        for r in g.itertuples():
            with np.load(base / r.traj_file) as z:
                x, y = z["x"], z["y"]
            label = name.upper() + (f" #{r.robot_id}" if scene.n_robots > 1 else "")
            ax.plot(
                x,
                y,
                ["--", "-", "-.", ":"][i % 4],
                color=color,
                lw=2,
                label=f"{label} ({r.end_reason}, {r.path_length:.1f} m)",
            )
            if not r.success:
                ax.plot(
                    x[-1],
                    y[-1],
                    marker="X" if r.end_reason == "collision" else "x",
                    ms=10,
                    mew=2,
                    color=color,
                    zorder=6,
                )
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=2, fontsize=9)
    out = Path(out_png)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=180)
    return out


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("runs_csv")
    parser.add_argument("--scene", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    plot_trajectories(args.runs_csv, args.scene, args.out)
