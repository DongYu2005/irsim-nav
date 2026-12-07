"""从实验结果回放轨迹，导出对比动画（演示视频素材，负责人：浩文）。

不重新仿真：读 results/<exp>/runs.csv、env.json 和 traj/*.npz，把同一场景里几个方法（或同一方法的
几组参数）的回合并排画出来，按仿真时间同步播放。命令行入口是 scripts/make_clip.py。

    from nav.video import render_clip
    render_clip("results/main", "u_shape_test_003", "clips/u3.mp4", labels=["apf", "dwa"])

图里的文字一律英文（中文字体在别人电脑上不一定有）。
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np
import pandas as pd

from nav.scene_io import ROBOT_COLORS, draw_scene, load_scene, repo_root
from nav.types import DT


@dataclass
class Episode:
    """一个回合（一个方法 × 一个场景）里所有车的轨迹和结果。"""

    label: str
    run_id: str
    rows: pd.DataFrame          # runs.csv 里这个回合的行，按 robot_id 排序
    trajs: list[dict]           # 每辆车的 npz 内容

    @property
    def n_steps(self) -> int:
        return max(len(t["x"]) for t in self.trajs) - 1


def _label_of(run_id: str, scene_id: str) -> str:
    """run_id = e<四位>_<label>_<scene_id>，取出 label。"""
    suffix = "_" + scene_id
    if not run_id.endswith(suffix) or not run_id.startswith("e"):
        raise ValueError(f"run_id {run_id!r} 的格式不是 e<编号>_<label>_{scene_id}")
    return run_id[len("e0000_"):-len(suffix)]


def load_episodes(results_dir: Path | str, scene_id: str, labels: Sequence[str] | None = None) -> list[Episode]:
    """读出一个场景的若干回合。labels 为 None 时取全部，否则按给定顺序。"""
    results_dir = Path(results_dir)
    df = pd.read_csv(results_dir / "runs.csv", encoding="utf-8")
    df = df[df["scene_id"] == scene_id]
    if df.empty:
        raise ValueError(f"{results_dir / 'runs.csv'} 里没有场景 {scene_id!r}")
    by_label: dict[str, Episode] = {}
    for run_id, rows in df.groupby("run_id", sort=False):
        rows = rows.sort_values("robot_id")
        if (rows["end_reason"] == "error").any():
            continue
        trajs = []
        for f in rows["traj_file"]:
            if not isinstance(f, str) or not (results_dir / f).is_file():
                raise FileNotFoundError(f"缺少轨迹文件 {results_dir / str(f)}（traj/ 不进仓库，要在跑实验的电脑上导出）")
            with np.load(results_dir / f) as z:
                trajs.append({k: z[k] for k in ("t", "x", "y", "theta")})
        label = _label_of(str(run_id), scene_id)
        by_label[label] = Episode(label=label, run_id=str(run_id), rows=rows, trajs=trajs)
    if labels is None:
        return list(by_label.values())
    missing = [lb for lb in labels if lb not in by_label]
    if missing:
        raise ValueError(f"场景 {scene_id} 没有这些方法的回合：{missing}；有的是 {sorted(by_label)}")
    return [by_label[lb] for lb in labels]


def scene_path_for(results_dir: Path | str, scene_id: str) -> Path:
    """从 env.json 的 scenes_resolved 找到场景 YAML。"""
    env = json.loads((Path(results_dir) / "env.json").read_text(encoding="utf-8"))
    for p in env.get("scenes_resolved", []):
        if Path(p).stem == scene_id:
            path = Path(p)
            return path if path.is_absolute() else repo_root() / path
    raise ValueError(f"env.json 的 scenes_resolved 里没有 {scene_id!r}")


def _outcome_text(ep: Episode) -> str:
    """面板标题里的结果，例如 'success 20.8 s, 16.4 m' 或 'collision (obstacle) at 3.5 s'。"""
    parts = []
    for _, r in ep.rows.iterrows():
        if r["end_reason"] == "success":
            parts.append(f"success {r['sim_time']:.1f} s, {r['path_length']:.1f} m")
        elif r["end_reason"] == "collision":
            parts.append(f"collision ({r['collision_with']}) at {r['sim_time']:.1f} s")
        else:
            parts.append(f"{r['end_reason']} at {r['sim_time']:.1f} s")
    if len(parts) == 1:
        return parts[0]
    n_ok = int((ep.rows["end_reason"] == "success").sum())
    return f"{n_ok}/{len(parts)} robots arrived"


def render_clip(
    results_dir: Path | str,
    scene_id: str,
    out_path: Path | str,
    labels: Sequence[str] | None = None,
    titles: Sequence[str] | None = None,
    speed: float = 4.0,
    fps: int = 20,
    hold: float = 2.0,
    max_time: float | None = None,
    dpi: int = 100,
) -> Path:
    """把一个场景里若干回合并排做成动画，返回输出路径。

    参数
    ----
    results_dir : results/<exp>，里面要有 runs.csv、env.json、traj/。
    scene_id    : 场景。
    out_path    : .mp4（需要 ffmpeg）或 .gif。
    labels      : 要并排的回合，按方法 label（run_id 中间那段，一般就是方法名）；None 表示全部。
    titles      : 每个面板标题里的名字，默认用 label。
    speed       : 播放倍速（仿真秒 / 视频秒）。
    fps         : 帧率。
    hold        : 全部结束后停在最后一帧的秒数。
    max_time    : 只播放前 max_time 仿真秒（超时的回合很长时用）。
    """
    from matplotlib import animation
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.patches import Circle

    results_dir = Path(results_dir)
    out_path = Path(out_path)
    episodes = load_episodes(results_dir, scene_id, labels)
    if not episodes:
        raise ValueError(f"场景 {scene_id} 没有可播放的回合")
    titles = list(titles) if titles else [ep.label for ep in episodes]
    if len(titles) != len(episodes):
        raise ValueError("titles 的个数要和回合数一致")
    scene = load_scene(scene_path_for(results_dir, scene_id))

    total_steps = max(ep.n_steps for ep in episodes)
    if max_time is not None:
        total_steps = min(total_steps, int(round(max_time / DT)))
    steps_per_frame = speed / (fps * DT)
    n_play = int(math.ceil(total_steps / steps_per_frame)) + 1
    n_frames = n_play + int(round(hold * fps))

    n = len(episodes)
    fig = Figure(figsize=(4.6 * n, 5.0), dpi=dpi)
    FigureCanvasAgg(fig)
    clock = fig.suptitle("", fontsize=12)
    artists = []
    for i, (ep, title) in enumerate(zip(episodes, titles)):
        ax = fig.add_subplot(1, n, i + 1)
        draw_scene(ax, scene)
        ax.set_xlabel("")
        ax.set_ylabel("")
        ax.tick_params(labelsize=7)
        ax.set_title(f"{title}\n", fontsize=10)
        per_robot = []
        for k, tr in enumerate(ep.trajs):
            c = ROBOT_COLORS[k % len(ROBOT_COLORS)]
            (line,) = ax.plot([], [], color=c, linewidth=1.6, zorder=4)
            body = Circle((tr["x"][0], tr["y"][0]), scene.robot_radius, facecolor=c, edgecolor="black",
                          linewidth=0.8, zorder=5)
            ax.add_patch(body)
            (head,) = ax.plot([], [], color="black", linewidth=1.2, zorder=6)
            (end_mark,) = ax.plot([], [], linestyle="none", zorder=7)
            per_robot.append((tr, line, body, head, end_mark))
        artists.append((ax, ep, title, per_robot))

    def frame(fi: int):
        step = min(int(round(fi * steps_per_frame)), total_steps)
        clock.set_text(f"{scene.scene_id}    t = {step * DT:5.1f} s    (x{speed:g})")
        changed = [clock]
        for ax, ep, title, per_robot in artists:
            all_done = True
            for k, (tr, line, body, head, end_mark) in enumerate(per_robot):
                last = len(tr["x"]) - 1
                j = min(step, last)
                line.set_data(tr["x"][: j + 1], tr["y"][: j + 1])
                x, y, th = tr["x"][j], tr["y"][j], tr["theta"][j]
                body.center = (x, y)
                head.set_data([x, x + 0.45 * math.cos(th)], [y, y + 0.45 * math.sin(th)])
                done = step >= last
                all_done &= done
                reason = ep.rows.iloc[k]["end_reason"]
                if done and reason != "success":
                    style = {"collision": ("X", "#d62728"), "timeout": ("s", "#ff7f0e")}.get(reason, ("x", "black"))
                    end_mark.set_data([x], [y])
                    end_mark.set_marker(style[0])
                    end_mark.set_markersize(13)
                    end_mark.set_markerfacecolor(style[1])
                    end_mark.set_markeredgecolor("black")
                else:
                    end_mark.set_data([], [])
                changed += [line, body, head, end_mark]
            if all_done:
                status = _outcome_text(ep)
            elif step >= total_steps:           # max_time 截断了，回合还没结束
                status = f"still running (clip cut at {total_steps * DT:.0f} s)"
            else:
                status = ""
            ax.set_title(f"{title}\n{status}", fontsize=10)
        return changed

    fig.tight_layout(rect=(0, 0, 1, 0.95))
    ani = animation.FuncAnimation(fig, frame, frames=n_frames, blit=False)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    suffix = out_path.suffix.lower()
    if suffix == ".mp4":
        writer = animation.FFMpegWriter(fps=fps, codec="libx264", extra_args=["-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2:color=white", "-pix_fmt", "yuv420p"])
        # libx264 + yuv420p 要求宽高是偶数；Figure 的像素尺寸可能因浮点舍入差 1
    elif suffix == ".gif":
        writer = animation.PillowWriter(fps=fps)
    else:
        raise ValueError(f"只支持 .mp4 和 .gif，收到 {out_path.name}")
    ani.save(str(out_path), writer=writer, dpi=dpi)
    return out_path
