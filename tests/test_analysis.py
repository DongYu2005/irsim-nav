"""验收测试：结果统计和失败分类（负责人：天健）。模块还没实现时自动跳过。

通过标准：summary.py 在 results/sample/runs.csv 上输出的表格含有约定的列。
"""
from __future__ import annotations

import pandas as pd
import pytest

from analysis import classify_fail, summary
from conftest import ROOT

SAMPLE_CSV = ROOT / "results" / "sample" / "runs.csv"


def test_sample_data_is_committed():
    """样例数据本身由底座提供：要有成功、碰撞、超时三种结果。"""
    df = pd.read_csv(SAMPLE_CSV, encoding="utf-8")
    assert {"success", "collision", "timeout"} <= set(df["end_reason"])
    for rel in df["traj_file"]:
        assert (SAMPLE_CSV.parent / rel).is_file()
    assert (SAMPLE_CSV.parent / "env.json").is_file()


def test_summary_has_agreed_columns():
    try:
        table = summary.summarize(SAMPLE_CSV)
    except NotImplementedError:
        pytest.skip("analysis.summary.summarize 尚未实现（天健）")

    assert isinstance(table, pd.DataFrame)
    assert list(table.columns) == list(summary.SUMMARY_COLUMNS)

    runs = pd.read_csv(SAMPLE_CSV, encoding="utf-8")
    assert set(table["method"]) == set(runs["method"])
    for _, row in table.iterrows():
        sub = runs[runs["method"] == row["method"]]
        if row["scene_type"] != "all":
            sub = sub[sub["scene_type"] == row["scene_type"]]
        n, k = len(sub), int(sub["success"].sum())
        assert row["n_total"] == n and row["n_success"] == k
        assert row["success_rate"] == f"{k}/{n}"                    # "成功次数/总次数"
        assert row["collision_rate"] == f"{int((sub['end_reason'] == 'collision').sum())}/{n}"
        assert row["n_valid"] == k                                  # 路径长度等只统计成功样本
        if k == 0:
            assert pd.isna(row["path_length_mean"]) and pd.isna(row["completion_time_mean"])
        else:
            assert row["path_length_mean"] == pytest.approx(sub.loc[sub["success"] == 1, "path_length"].mean())
    assert (table["scene_type"] == "all").sum() == runs["method"].nunique()


def test_classify_labels():
    try:
        out = classify_fail.classify(SAMPLE_CSV)
    except NotImplementedError:
        pytest.skip("analysis.classify_fail.classify 尚未实现（天健）")

    assert "fail_label" in out.columns and len(out) == len(pd.read_csv(SAMPLE_CSV, encoding="utf-8"))
    assert set(out["fail_label"]) <= set(classify_fail.FAIL_LABELS)
    assert (out.loc[out["end_reason"] == "collision", "fail_label"] == "collision").all()
    assert out.loc[out["end_reason"] == "success", "fail_label"].isin(["ok", "detour"]).all()
    assert out.loc[out["end_reason"] == "timeout", "fail_label"].isin(["stall", "timeout"]).all()
