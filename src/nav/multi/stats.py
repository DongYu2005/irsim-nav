"""多车实验的统计比较：成功率的置信区间、按场景类别拆分、配对检验。

    python -m nav.multi.stats results/multi3_r2 results/multi3_r4 results/multi3_r8

"成功"按场景算：一个回合里所有车都到达才算成功（all_ok）。同一个场景在每种方法下各跑一次，
所以方法之间是**配对**比较：同一批场景、同一个感知半径。

输出四张表：
1. 每个 (感知半径, 方法)：成功场景数 / 场景数、Wilson 95% 置信区间、到达车数、碰撞车数、
   所有车都到达时的平均完成时间（makespan）。
2. 每种方法在三个半径合起来的成功率（同上，按"场景 × 半径"计）。
3. 按场景类别拆分的成功数（scene_id 形如 m3_<类别>_<种子>）。
4. 配对检验：总成功率最高的方法和其他每种方法比较。对每个"场景 × 半径"，数 b = 只有最好的方法成功、
   c = 只有对方成功，用 McNemar 精确检验（b + c 次里 b 次的二项检验，双侧）。
   多个比较用 Holm 方法校正 p 值。注意：同一个场景在三个半径下的结果不独立，合并后的 p 值偏乐观，
   所以也给出每个半径单独的 b、c。

不依赖 scipy（项目没有装），二项分布和 Wilson 区间用标准库算。
"""
from __future__ import annotations

import argparse
import math
import re
from pathlib import Path

import pandas as pd

from nav.multi.report import load

Z95 = 1.959963984540054


def wilson(k: int, n: int, z: float = Z95) -> tuple[float, float]:
    """二项比例 k/n 的 Wilson 置信区间。"""
    if n == 0:
        return float("nan"), float("nan")
    p = k / n
    den = 1 + z * z / n
    mid = (p + z * z / (2 * n)) / den
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return max(0.0, mid - half), min(1.0, mid + half)


def mcnemar_exact(b: int, c: int) -> float:
    """McNemar 精确检验的双侧 p 值：在 b + c 次不一致里，b 服从 Binomial(b + c, 0.5)。"""
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    tail = sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n
    return min(1.0, 2 * tail)


def holm(pvals: list[float]) -> list[float]:
    """Holm 校正（逐步向下），返回与输入同序的校正后 p 值。"""
    order = sorted(range(len(pvals)), key=lambda i: pvals[i])
    out = [0.0] * len(pvals)
    running = 0.0
    for rank, i in enumerate(order):
        running = max(running, min(1.0, (len(pvals) - rank) * pvals[i]))
        out[i] = running
    return out


def _family(scene_id: str) -> str:
    """m3_<类别>_<种子> -> <类别>；其他命名的场景原样返回。"""
    m = re.match(r"^m3_(.+)_\d+$", scene_id)
    return m.group(1) if m else scene_id


def episodes(df: pd.DataFrame) -> pd.DataFrame:
    """按回合汇总：每个 (感知半径, 方法, 场景) 一行。"""
    g = df.groupby(["sensing_radius", "method", "scene_id"], sort=False)
    ep = g.agg(ok=("success", "min"), n_robots=("n_robots", "first"), arrived=("success", "sum"),
               collided=("end_reason", lambda s: int((s == "collision").sum())), makespan=("sim_time", "max")).reset_index()
    ep["ok"] = ep["ok"].astype(int)
    ep["family"] = ep["scene_id"].map(_family)
    return ep


def _row(sub: pd.DataFrame) -> dict:
    k, n = int(sub["ok"].sum()), len(sub)
    lo, hi = wilson(k, n)
    ms = sub.loc[sub["ok"] == 1, "makespan"]
    return {"ok": f"{k}/{n}", "rate": round(k / n, 3), "ci95": f"[{lo:.2f}, {hi:.2f}]",
            "robots": f"{int(sub['arrived'].sum())}/{int(sub['n_robots'].sum())}", "collided": int(sub["collided"].sum()),
            "makespan": round(float(ms.mean()), 1) if len(ms) else float("nan")}


def per_radius(ep: pd.DataFrame) -> pd.DataFrame:
    rows = [{"r": r, "method": m, **_row(sub)} for (r, m), sub in ep.groupby(["sensing_radius", "method"], sort=False)]
    return pd.DataFrame(rows)


def pooled(ep: pd.DataFrame) -> pd.DataFrame:
    rows = [{"method": m, **_row(sub)} for m, sub in ep.groupby("method", sort=False)]
    return pd.DataFrame(rows).sort_values("rate", ascending=False, kind="stable")


def by_family(ep: pd.DataFrame) -> pd.DataFrame:
    t = ep.pivot_table(index="method", columns=["family"], values="ok", aggfunc="sum", sort=False)
    n = ep[ep["method"] == ep["method"].iloc[0]].groupby("family").size()
    t.columns = [f"{c} (/{n[c]})" for c in t.columns]
    return t


def paired(ep: pd.DataFrame, best: str) -> pd.DataFrame:
    wide = ep.pivot_table(index=["sensing_radius", "scene_id"], columns="method", values="ok")
    rows = []
    for m in wide.columns:
        if m == best:
            continue
        a, o = wide[best], wide[m]
        b, c = int(((a == 1) & (o == 0)).sum()), int(((a == 0) & (o == 1)).sum())
        per_r = []
        for r in sorted(wide.index.get_level_values(0).unique()):
            ar, orr = a.loc[r], o.loc[r]
            per_r.append(f"{int(((ar == 1) & (orr == 0)).sum())}:{int(((ar == 0) & (orr == 1)).sum())}")
        rows.append({"vs": m, "best_only": b, "other_only": c, "by_radius": " ".join(per_r), "p": mcnemar_exact(b, c)})
    out = pd.DataFrame(rows)
    out["p_holm"] = holm(out["p"].tolist())
    out["p"] = out["p"].map(lambda x: f"{x:.2g}")
    out["p_holm"] = out["p_holm"].map(lambda x: f"{x:.2g}")
    return out.sort_values("other_only", ascending=False, kind="stable")


def main() -> None:
    ap = argparse.ArgumentParser(description="多车实验的统计比较")
    ap.add_argument("dirs", nargs="+", type=Path, help="results/<实验名> 目录，可以给多个（通常是同一批场景的三个半径）")
    ap.add_argument("--best", default=None, help="配对检验的参照方法（默认取总成功率最高的）")
    args = ap.parse_args()
    ep = episodes(load(args.dirs))
    pd.set_option("display.width", 250)
    pd.set_option("display.max_columns", 30)
    print("== 每个感知半径（成功 = 所有车都到达）")
    print(per_radius(ep).to_string(index=False))
    pool = pooled(ep)
    print("\n== 三个半径合起来（按 场景 × 半径 计）")
    print(pool.to_string(index=False))
    print("\n== 按场景类别（三个半径合起来的成功数）")
    print(by_family(ep).to_string())
    best = args.best or pool.iloc[0]["method"]
    print(f"\n== 配对检验：{best} 对其他方法（best_only = 只有 {best} 成功的 场景×半径 数，other_only 相反；"
          f"by_radius 是每个半径的 best_only:other_only）")
    print(paired(ep, best).to_string(index=False))


if __name__ == "__main__":
    main()
