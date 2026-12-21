"""参数实验曲线。负责人：天健。"""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path


def plot_param_curve(
    runs_csv: Path | str,
    param: str,
    out_png: Path | str,
    metrics: Sequence[str] = ("success_rate", "path_length", "completion_time"),
) -> Path:
    """画"一个参数取三个水平"的实验结果。

    输入
    ----
    runs_csv : results/param/runs.csv。同一种方法跑了三组参数，区别记录在 method_params
               这一列里（JSON 字符串，用 json.loads 解析）。
    param    : 要看的参数名，例如 "predict_time"（DWA）或 "d0"（APF）。
               多车实验的感知半径直接用 sensing_radius 这一列，param 传 "sensing_radius"。
    out_png  : 输出图片路径。
    metrics  : 要画的指标，每个指标一个子图。

    输出：out_png。

    要求
    ----
    - 横轴是参数的三个水平，纵轴是指标；按 scene_type 分成几条线，再加一条全部场景的线；
    - success_rate 画成比例，并在点旁边标"成功次数/总次数"；
    - path_length、completion_time 只统计成功样本，画均值和误差棒（标准差），
      并标出样本数；某个水平没有成功样本时那个点留空，不要画成 0；
    - 图里的文字用英文。

    命令行（建议）
        python -m analysis.plot_param results/param/runs.csv --param predict_time --out figs/param.png
    """
    import json

    import numpy as np
    import pandas as pd
    from matplotlib.figure import Figure

    df = pd.read_csv(runs_csv, dtype={"git_commit": str}, encoding="utf-8")
    if param not in df:
        df[param] = df.method_params.map(lambda s: json.loads(s).get(param))
    df = df.dropna(subset=[param])
    levels = sorted(df[param].unique())
    if not levels:
        raise ValueError(param)
    fig = Figure(figsize=(5.2 * len(metrics), 4.6))
    axes = fig.subplots(1, len(metrics), squeeze=False)[0]
    colors = ["#255fac", "#b8500e", "#008577", "#252744"]
    scenes = [*sorted(df.scene_type.unique()), "all"]
    for i, scene in enumerate(scenes):
        sub = df if scene == "all" else df[df.scene_type == scene]
        color = colors[i % len(colors)]
        # Dodge overlapping sample counts within each categorical level.
        xs = np.arange(len(levels)) + (i - (len(scenes) - 1) / 2) * 0.19
        for ax, m in zip(axes, metrics):
            ys = []
            for x, level in zip(xs, levels):
                g = sub[sub[param] == level]
                ok = g[g.success == 1]
                if m == "success_rate":
                    y = g.success.mean()
                    label = f"{len(ok)}/{len(g)}"
                else:
                    y = ok[m].mean()
                    label = f"n={len(ok)}"
                    if len(ok) > 1:
                        ax.errorbar(
                            x, y, yerr=ok[m].std(), color=color, capsize=3, alpha=0.7
                        )
                ys.append(y)
                if pd.notna(y):
                    ax.annotate(
                        label,
                        (x, y),
                        xytext=(0, 7),
                        textcoords="offset points",
                        ha="center",
                        fontsize=8,
                        color=color,
                        bbox={"fc": "white", "ec": "none", "pad": 0.2, "alpha": 0.87},
                    )
            ax.plot(
                xs,
                ys,
                marker="os^D"[i % 4],
                label=scene.replace("_", " ").title(),
                color=color,
                lw=1.6,
            )
    for ax, m in zip(axes, metrics):
        ax.set_xticks(range(len(levels)), [str(x) for x in levels])
        ax.set_xlabel(param)
        ax.set_xlim(-0.5, len(levels) - 0.5)
        ax.set_title(
            {
                "success_rate": "Success rate",
                "path_length": "Path length (m)",
                "completion_time": "Completion time (s)",
            }.get(m, m)
        )
        ax.grid(axis="y", alpha=0.18)
        ax.spines[["top", "right"]].set_visible(False)
        if m == "success_rate":
            ax.set_ylim(-0.05, 1.13)
        else:
            ax.margins(y=0.15)
    fig.legend(
        *axes[0].get_legend_handles_labels(),
        loc="lower center",
        ncol=len(scenes),
        frameon=False,
    )
    fig.tight_layout(rect=(0, 0.09, 1, 1))
    out = Path(out_png)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=180)
    return out


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("runs_csv")
    parser.add_argument("--param", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    plot_param_curve(args.runs_csv, args.param, args.out)
