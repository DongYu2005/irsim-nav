"""结果统计表。负责人：天健。

样例数据在 results/sample/runs.csv，字段说明见 docs/interface.md 第 5 节。
"""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path

import pandas as pd

# 汇总表必须包含的列（顺序也按这个来）。tests/test_analysis.py 检查的就是它。
SUMMARY_COLUMNS: tuple[str, ...] = (
    "method",  # 方法名
    "scene_type",  # 场景类型；另加一行 scene_type="all" 表示全部场景合计
    "n_total",  # 总回合数（行数）
    "n_success",  # 成功次数
    "success_rate",  # 到达率，字符串 "成功次数/总次数"，例如 "8/10"
    "n_collision",  # 碰撞次数
    "collision_rate",  # 碰撞率，字符串 "碰撞次数/总次数"
    "n_timeout",  # 超时次数
    "path_length_mean",  # 路径长度均值 [m]，只统计成功样本
    "path_length_std",  # 路径长度标准差，只统计成功样本
    "completion_time_mean",  # 完成时间均值 [s]，只统计成功样本
    "completion_time_std",  # 完成时间标准差，只统计成功样本
    "n_valid",  # 上面四个均值 / 标准差用到的样本数（= n_success）
    "detour_ratio_mean",  # 绕远比例 path_length / astar_length 的均值，只统计成功样本
    "min_clearance_mean",  # 最小净空均值 [m]，只统计成功样本
    "decision_ms_mean",  # 单步决策耗时均值 [ms]，统计全部样本
)


def summarize(
    runs_csv: Path | str, group_by: Sequence[str] = ("method", "scene_type")
) -> pd.DataFrame:
    """读 runs.csv，按 (method, scene_type) 汇总。

    输入
    ----
    runs_csv : results/<exp>/runs.csv。列定义见 nav.types.CSV_COLUMNS / docs/interface.md。
               读的时候注意：空单元格表示"没有值"（例如失败回合的 completion_time），
               用 `pd.read_csv(path, encoding="utf-8")` 读进来是 NaN。
    group_by : 分组列，默认 ("method", "scene_type")。参数实验时可以传
               ("method_params", "scene_type") 之类。

    输出
    ----
    DataFrame，列为 SUMMARY_COLUMNS（group_by 不是默认值时，前两列换成 group_by 的列）。
    每个 method 除了各 scene_type 一行，还要有一行 scene_type="all"。

    统计口径（写报告时也按这个来）
    ----
    - 到达率、碰撞率写成"成功次数/总次数"的字符串，不要只写百分比（每组只有 10 个样本）。
    - 路径长度、完成时间**只统计成功样本**，并在 n_valid 里注明样本数；n_valid=0 时填 NaN。
      n_valid=1 时标准差填 NaN。
    - end_reason="error" 的行计入 n_total，但不算成功、碰撞或超时；汇总后如果有 error，
      打印一条警告。
    - 多车实验每辆车一行；需要"整个回合是否全部成功"时按 run_id 聚合，另写一个函数。

    命令行（建议）
    ----
        python -m analysis.summary results/main/runs.csv --out results/main/summary.csv
    同时在终端打印成 Markdown 表格，方便贴进报告。
    """
    return aggregate(
        pd.read_csv(runs_csv, encoding="utf-8", dtype={"git_commit": str}), group_by
    )


def aggregate(df, group_by=("method", "scene_type")):
    import warnings

    keys = list(group_by)
    if "error" in df.end_reason.values:
        warnings.warn("error runs included in totals", RuntimeWarning)
    if "scene_type" in keys:
        df = pd.concat([df, df.assign(scene_type="all")], ignore_index=True)
    rows = []
    for labels, g in df.groupby(keys, dropna=False):
        ok = g[g.success.eq(1)]
        n, k, c = len(g), len(ok), g.end_reason.eq("collision").sum()
        ratio = ok.path_length / ok.astar_length.where(ok.astar_length.gt(0))
        rows.append(
            [
                *labels,
                n,
                k,
                f"{k}/{n}",
                c,
                f"{c}/{n}",
                g.end_reason.eq("timeout").sum(),
                ok.path_length.mean(),
                ok.path_length.std(),
                ok.completion_time.mean(),
                ok.completion_time.std(),
                k,
                ratio.mean(),
                ok.min_clearance.mean(),
                g.decision_ms_mean.mean(),
            ]
        )
    return pd.DataFrame(rows, columns=keys + list(SUMMARY_COLUMNS[2:]))


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("runs_csv")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    table = summarize(args.runs_csv)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        table.to_csv(args.out, index=False, encoding="utf-8")
    print(" | ".join(table.columns))
    print(" | ".join(["---"] * len(table.columns)))
    for row in table.round(5).itertuples(index=False, name=None):
        print(" | ".join(map(str, row)))
