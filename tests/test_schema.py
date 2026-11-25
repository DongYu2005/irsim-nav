"""CSV 的列名和顺序必须与任务书 5.5 / docs/interface.md 完全一致。

这份列表是手写的"合同副本"。改 nav.types.EpisodeRow 会让这个测试失败——
那正是它的作用：改列之前先跟全组商量。
"""
from __future__ import annotations

import csv

import numpy as np

from nav.runner import run_batch
from nav.types import CSV_COLUMNS, TRAJ_FIELDS

EXPECTED_COLUMNS = [
    "exp_name", "run_id", "episode_id",
    "method", "method_params",
    "scene_id", "scene_type", "split", "seed",
    "n_robots", "robot_id", "sensing_radius",
    "success",
    "end_reason",
    "collision_with",
    "collision_source",
    "steps", "sim_time",
    "path_length",
    "completion_time",
    "astar_length",
    "min_clearance",
    "min_robot_clearance",
    "decision_ms_mean", "decision_ms_p95", "decision_ms_max",
    "n_clipped",
    "traj_file",
    "irsim_version", "python_version", "cpu", "git_commit", "timestamp",
]

EXPECTED_TRAJ_FIELDS = ["t", "x", "y", "theta", "v_cmd", "w_cmd", "v", "w", "decision_ms", "clipped"]


def test_csv_columns_match_contract():
    assert list(CSV_COLUMNS) == EXPECTED_COLUMNS


def test_traj_fields_match_contract():
    assert list(TRAJ_FIELDS) == EXPECTED_TRAJ_FIELDS


def test_written_files_follow_contract(root, tmp_path):
    cfg = {
        "name": "schema_check",
        "scenes": ["scenes/sample/narrow_demo.yaml"],
        "split": "sample",
        "methods": [{"name": "goal_seeker", "params_file": None}],
        "max_time": 120,
        "workers": 1,
        "save_traj": True,
    }
    csv_path = run_batch(cfg, tmp_path / "out", root=root, verbose=False)

    with csv_path.open("r", encoding="utf-8", newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        rows = list(reader)
    assert header == EXPECTED_COLUMNS
    assert len(rows) == 1 and len(rows[0]) == len(EXPECTED_COLUMNS)
    row = dict(zip(header, rows[0]))
    assert row["end_reason"] == "success" and row["success"] == "1"
    assert row["completion_time"] == row["sim_time"]
    assert row["sensing_radius"] == "" and row["collision_with"] == ""
    assert row["min_robot_clearance"] == ""          # 单车：没有其他车
    assert row["traj_file"] == f"traj/{row['run_id']}_0.npz"

    traj = np.load(csv_path.parent / row["traj_file"])
    assert sorted(traj.files) == sorted(EXPECTED_TRAJ_FIELDS)
    n = int(row["steps"]) + 1                       # 每步一行 + 终止位姿一行
    assert all(len(traj[k]) == n for k in EXPECTED_TRAJ_FIELDS)
    assert np.isnan(traj["v_cmd"][-1]) and not np.isnan(traj["x"][-1])
    assert (csv_path.parent / "env.json").is_file()
