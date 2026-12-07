"""多车实验的汇总表：按回合（而不是按车）统计。

    python -m nav.multi.report results/multi_r2 results/multi_r4 results/multi_r8

每个 (感知半径, 方法) 一行：
    all_ok      所有车都到达的回合数 / 回合总数
    robots_ok   到达的车数 / 车总数
    collided    碰撞的车数
    timeout     超时的车数（多车里基本就是死锁或互相等）
    makespan    最后一辆车到达的时间 [s]，只统计所有车都到达的回合，取均值
    min_gap     所有回合里车与车的最小间距 [m]（车体表面到表面）
加 --by-scene 时改为每个 (场景, 方法) 在各个半径下"到达车数/车数"的明细。
"""
from __future__ import annotations

import argparse
from pathlib import Path

import pandas as pd


def load(dirs: list[Path]) -> pd.DataFrame:
    return pd.concat([pd.read_csv(Path(d) / "runs.csv", encoding="utf-8") for d in dirs], ignore_index=True)


def summarize(df: pd.DataFrame) -> pd.DataFrame:
    rows = []
    for (radius, method), sub in df.groupby(["sensing_radius", "method"], sort=False, dropna=False):
        eps = sub.groupby("run_id")
        ok = eps["success"].min() == 1
        makespan = eps["sim_time"].max()[ok]
        rows.append({
            "sensing_radius": radius,
            "method": method,
            "all_ok": f"{int(ok.sum())}/{len(ok)}",
            "robots_ok": f"{int(sub['success'].sum())}/{len(sub)}",
            "collided": int((sub["end_reason"] == "collision").sum()),
            "timeout": int((sub["end_reason"] == "timeout").sum()),
            "makespan": round(float(makespan.mean()), 1) if len(makespan) else float("nan"),
            "min_gap": round(float(sub["min_robot_clearance"].min()), 3),
        })
    return pd.DataFrame(rows)


def by_scene(df: pd.DataFrame) -> pd.DataFrame:
    g = df.groupby(["scene_id", "method", "sensing_radius"], sort=False)["success"].agg(lambda s: f"{int(s.sum())}/{len(s)}")
    return g.unstack("sensing_radius").reset_index()


def main() -> None:
    ap = argparse.ArgumentParser(description="多车实验汇总")
    ap.add_argument("dirs", nargs="+", type=Path, help="results/<实验名> 目录，可以给多个")
    ap.add_argument("--by-scene", action="store_true", help="按场景列出明细")
    ap.add_argument("--prefix", default=None, help="只统计 scene_id 以它开头的场景，例如 mr_ 或 m2_")
    args = ap.parse_args()
    df = load(args.dirs)
    if args.prefix:
        df = df[df["scene_id"].str.startswith(args.prefix)]
    table = by_scene(df) if args.by_scene else summarize(df)
    print(table.to_string(index=False))


if __name__ == "__main__":
    main()
