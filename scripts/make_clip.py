"""从实验结果导出并排对比动画（演示视频素材）。

    python scripts/make_clip.py --results results/sample --scene u_shape_demo --labels goal_seeker dwa --out clips/u.mp4
    python scripts/make_clip.py --results results/main --scene narrow_test_004 --out clips/n4.gif --speed 6
    python scripts/make_clip.py --results results/main --list            # 列出每个场景各方法的结果，挑素材用

只读 runs.csv / env.json / traj/，不重新仿真；traj/ 不进仓库，要在跑实验的那台电脑上导出。
clips/ 已在 .gitignore 里（*.mp4、*.gif），视频文件放网盘。
"""
from __future__ import annotations

import argparse
from pathlib import Path

import pandas as pd

from nav.video import render_clip


def list_outcomes(results_dir: Path) -> None:
    df = pd.read_csv(results_dir / "runs.csv", encoding="utf-8")
    df["label"] = [rid[len("e0000_"):-len(sid) - 1] for rid, sid in zip(df["run_id"], df["scene_id"])]
    df["cell"] = [
        f"{r}" + (f" {t:.0f}s" if r == "success" else "")
        for r, t in zip(df["end_reason"], df["sim_time"])
    ]
    table = df[df["robot_id"] == 0].pivot(index="scene_id", columns="label", values="cell")
    with pd.option_context("display.max_rows", None, "display.width", 200):
        print(table.fillna("-"))


def main() -> None:
    ap = argparse.ArgumentParser(description="从实验结果导出并排对比动画")
    ap.add_argument("--results", required=True, type=Path, help="results/<实验名>")
    ap.add_argument("--scene", help="场景 id")
    ap.add_argument("--labels", nargs="*", default=None, help="并排的方法 label，默认全部")
    ap.add_argument("--titles", nargs="*", default=None, help="面板标题（英文），默认用 label")
    ap.add_argument("--out", type=Path, help="输出 .mp4 或 .gif")
    ap.add_argument("--speed", type=float, default=4.0, help="倍速，默认 4")
    ap.add_argument("--fps", type=int, default=20)
    ap.add_argument("--max-time", type=float, default=None, help="只播放前若干仿真秒")
    ap.add_argument("--list", action="store_true", help="只列出各场景各方法的结果")
    args = ap.parse_args()

    if args.list:
        list_outcomes(args.results)
        return
    if not args.scene or not args.out:
        ap.error("需要 --scene 和 --out（或者用 --list）")
    out = render_clip(args.results, args.scene, args.out, labels=args.labels, titles=args.titles,
                      speed=args.speed, fps=args.fps, max_time=args.max_time)
    print(f"已保存 {out}")


if __name__ == "__main__":
    main()
