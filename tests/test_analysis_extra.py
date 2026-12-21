from pathlib import Path

import numpy as np
import pandas as pd
import pytest

from analysis.classify_fail import classify_run
from analysis.plot_param import plot_param_curve
from analysis.plot_traj import plot_trajectories
from analysis.summary import summarize

ROOT = Path(__file__).resolve().parents[1] / "results"


def test_counts_and_means():
    path = ROOT / "sample/runs.csv"
    s = summarize(path)
    assert s.loc[s.n_valid == 0, "min_clearance_mean"].isna().all()
    assert s.decision_ms_mean.notna().all()
    assert s.path_length_std.isna().all()
    by = summarize(ROOT / "param/runs.csv", ("method_params", "scene_type"))
    assert len(by) == 12 and by.columns[2] == "n_total"


def test_thresholds(tmp_path):
    r = pd.Series({"end_reason": "timeout", "traj_file": "test.npz"})
    with pytest.raises(FileNotFoundError):
        classify_run(r, tmp_path)
    for d, label in [(0.299, "stall"), (0.3, "timeout")]:
        np.savez(tmp_path / r.traj_file, t=[0, 1, 11], x=[4, 0, d], y=[0, 0, 0])
        assert classify_run(r, tmp_path) == label
    r["end_reason"] = "success"
    r["astar_length"] = 2
    for d, label in [(3, "ok"), (3.01, "detour"), (1.99, "ok")]:
        r["path_length"] = d
        assert classify_run(r, tmp_path) == label


def test_plots(tmp_path):
    a = plot_trajectories(
        ROOT / "sample/runs.csv", "random_demo", tmp_path / "sample.png"
    )
    b = plot_param_curve(ROOT / "param/runs.csv", "d0", tmp_path / "curve.png")
    for f in (a, b):
        assert f.read_bytes().startswith(b"\x89PNG")
