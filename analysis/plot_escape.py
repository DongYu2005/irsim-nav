"""Issue #8 停滞逃逸消融轨迹图：同一艺术场景 G0 / G2 双面板。

用法：
    python -m analysis.plot_escape results/escape/runs.csv \
        --scene u_shape_test_005 --out docs/analysis/escape_u_shape_test_005.png

G0 为关闭逃逸的基础 APF，G2 只打开 use_escape；ESCAPE 段用红色叠加，
触发点用三角标记，成功终点画星标，失败终点画叉。图内文字使用英文。
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from matplotlib.figure import Figure

from nav.scene_io import draw_scene, load_scene


def _scene_for(base: Path, env: dict, scene_id: str):
    rel = next(
        Path(f.replace("\\", "/"))
        for f in env["scenes_resolved"]
        if Path(f.replace("\\", "/")).stem == scene_id
    )
    for root in (base, *base.parents, Path(__file__).resolve().parents[1]):
        cand = root / rel
        if cand.is_file():
            return load_scene(cand)
    raise FileNotFoundError(rel)


def _label_of(run_id: str) -> str:
    # e0000_g0_u_shape_test_005 -> g0
    return run_id.split("_")[1]


def plot_scene(runs_csv: str | Path, scene_id: str, out_png: str | Path) -> Path:
    import csv

    runs_csv = Path(runs_csv).resolve()
    base = runs_csv.parent
    env = json.loads((base / "env.json").read_text(encoding="utf-8"))
    scene = _scene_for(base, env, scene_id)

    with runs_csv.open(encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f) if r["scene_id"] == scene_id]
    by_label = {_label_of(r["run_id"]): r for r in rows}

    fig = Figure(figsize=(11.5, 5.6), layout="constrained")
    axes = fig.subplots(1, 2)
    titles = {
        "g0": "G0 baseline APF (escape off)",
        "g2": "G2 escape enabled",
    }
    colors = {"g0": "#BB4D12", "g2": "#008578"}

    for ax, label in zip(axes, ("g0", "g2")):
        draw_scene(ax, scene)
        r = by_label.get(label)
        if r is None:
            ax.set_title(f"{titles[label]} (missing)")
            continue
        z = np.load(base / r["traj_file"])
        x, y = z["x"], z["y"]
        color = colors[label]
        ax.plot(x, y, "--" if label == "g0" else "-", color=color, lw=1.8, zorder=3)

        esc = np.zeros(len(x), dtype=bool)
        triggers: list[int] = []
        dbg = base / r["traj_file"].replace(".npz", ".debug.jsonl")
        if dbg.is_file():
            modes = []
            for line in dbg.read_text(encoding="utf-8").splitlines():
                modes.append(int(json.loads(line).get("escape_mode", 0)))
            m = np.asarray(modes[: len(x)])
            esc[: len(m)] = m == 1
            triggers = [i for i in range(1, len(m)) if m[i - 1] == 0 and m[i] == 1]
        if esc.any():
            xe = np.ma.masked_where(~esc, x)
            ye = np.ma.masked_where(~esc, y)
            ax.plot(xe, ye, color="#D62728", lw=3.0, zorder=4, label="ESCAPE")
        if triggers:
            ax.scatter(x[triggers], y[triggers], marker="^", s=70,
                       color="#D62728", edgecolor="black", linewidth=0.6, zorder=6,
                       label="escape trigger")

        if r["success"] == "1":
            ax.scatter(x[-1], y[-1], marker="*", s=260, color="#008578",
                       edgecolor="white", linewidth=0.8, zorder=7)
            verdict = f"success {float(r['completion_time']):.1f}s"
        else:
            ax.scatter(x[-1], y[-1], marker="x", s=90, linewidths=2.5,
                       color=color, zorder=7)
            verdict = r["end_reason"]
        ax.set_title(f"{titles[label]}\n{verdict}, {float(r['path_length']):.1f} m",
                     fontsize=11)
        ax.set_aspect("equal")
        if label == "g2":
            ax.legend(loc="upper right", ncol=1, fontsize=9,
                      framealpha=0.9, edgecolor="none")

    out = Path(out_png)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=180)
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("runs_csv")
    ap.add_argument("--scene", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    p = plot_scene(args.runs_csv, args.scene, args.out)
    print(p)
