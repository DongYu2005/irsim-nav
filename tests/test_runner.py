"""run_batch：出错不中断、顺序固定、可复现、不覆盖旧结果、多进程。"""
from __future__ import annotations

import json

import pandas as pd
import pytest

from nav.runner import load_config, resolve_methods, resolve_scenes, run_batch
from nav.types import CSV_COLUMNS

# 这些列每次运行都会变（计时、时间戳），比较可复现性时排除
VOLATILE = ["decision_ms_mean", "decision_ms_p95", "decision_ms_max", "timestamp", "git_commit"]


def cfg(**over):
    base = {
        "name": "t",
        "scenes": ["scenes/sample/narrow_demo.yaml", "scenes/sample/random_demo.yaml"],
        "split": "sample",
        "methods": [{"name": "goal_seeker", "params_file": None}],
        "max_time": 20,
        "workers": 1,
        "save_traj": True,
    }
    base.update(over)
    return base


def test_error_episode_does_not_abort_batch(root, tmp_path, test_controllers):
    c = cfg(methods=[{"name": "_raising"}, {"name": "goal_seeker"}])
    csv_path = run_batch(c, tmp_path / "out", root=root, verbose=False)
    df = pd.read_csv(csv_path, encoding="utf-8")
    assert list(df.columns) == list(CSV_COLUMNS)
    assert len(df) == 4
    # 遍历顺序：方法在外层（按配置顺序），场景在内层（按 scene_id 排序）
    assert list(df["method"]) == ["_raising", "_raising", "goal_seeker", "goal_seeker"]
    assert list(df["scene_id"]) == ["narrow_demo", "random_demo"] * 2
    assert list(df["episode_id"]) == [0, 1, 2, 3]
    assert list(df["end_reason"]) == ["error", "error", "success", "collision"]
    assert (df["success"] == [0, 0, 1, 0]).all()
    err = df[df["end_reason"] == "error"]
    assert err["traj_file"].isna().all() and err["completion_time"].isna().all()
    assert (err["scene_type"] == ["narrow", "random"]).all()          # 出错的行也带着场景信息

    log = (csv_path.parent / "errors.log").read_text(encoding="utf-8")
    assert "boom" in log and "e0000__raising_narrow_demo" in log
    env = json.loads((csv_path.parent / "env.json").read_text(encoding="utf-8"))
    assert env["n_errors"] == 2 and env["n_rows"] == 4 and env["config"]["name"] == "t"
    assert env["scenes_resolved"] == ["scenes/sample/narrow_demo.yaml", "scenes/sample/random_demo.yaml"]


def test_reproducible_and_parallel_matches_serial(root, tmp_path):
    a = pd.read_csv(run_batch(cfg(), tmp_path / "a", root=root, verbose=False), encoding="utf-8")
    b = pd.read_csv(run_batch(cfg(), tmp_path / "b", root=root, verbose=False), encoding="utf-8")
    # 多进程（Windows 上是 spawn）：结果和行顺序都与单进程一致
    p = pd.read_csv(run_batch(cfg(), tmp_path / "p", root=root, workers=2, verbose=False), encoding="utf-8")
    pd.testing.assert_frame_equal(a.drop(columns=VOLATILE), b.drop(columns=VOLATILE))
    pd.testing.assert_frame_equal(a.drop(columns=VOLATILE), p.drop(columns=VOLATILE))
    assert (tmp_path / "p" / "traj" / "e0000_goal_seeker_narrow_demo_0.npz").is_file()


def test_existing_results_are_archived_not_deleted(root, tmp_path):
    out = tmp_path / "results" / "exp"
    c = cfg(scenes=["scenes/sample/narrow_demo.yaml"])
    first = run_batch(c, out, root=root, verbose=False)
    old = first.read_text(encoding="utf-8")
    with pytest.raises(FileExistsError):
        run_batch(c, out, root=root, verbose=False)
    run_batch(c, out, root=root, overwrite=True, verbose=False)
    archived = list((tmp_path / "results" / "_archive").glob("exp_*/runs.csv"))
    assert len(archived) == 1 and archived[0].read_text(encoding="utf-8") == old


def test_multi_robot_rows_and_sensing_radius(root, tmp_path):
    c = cfg(scenes=["scenes/sample/multi_*.yaml"], sensing_radius=4.0, max_time=3)
    df = pd.read_csv(run_batch(c, tmp_path / "m", root=root, verbose=False), encoding="utf-8")
    assert len(df) == 4 + 2                                           # 每辆车一行
    assert list(df["scene_id"]) == ["multi_circle4"] * 4 + ["multi_door_swap"] * 2
    assert list(df["robot_id"]) == [0, 1, 2, 3, 0, 1]
    assert list(df["n_robots"]) == [4] * 4 + [2] * 2
    assert (df["sensing_radius"] == 4.0).all()
    assert df.groupby("run_id")["episode_id"].nunique().eq(1).all()   # 同一回合的车共用 run_id
    assert df["traj_file"].is_unique


def test_split_filter_and_scene_order(root):
    scenes = resolve_scenes(["scenes/sample/*.yaml"], "sample", root)
    assert [p.stem for p in scenes] == sorted(p.stem for p in scenes) and len(scenes) == 5
    with pytest.raises(ValueError, match="split"):
        resolve_scenes(["scenes/sample/*.yaml"], "test", root)       # 样例场景不会混进测试集
    with pytest.raises(FileNotFoundError):
        resolve_scenes(["scenes/nope/*.yaml"], "sample", root)


def test_method_resolution(root):
    ms = resolve_methods(
        [
            {"name": "goal_seeker", "params_file": None},
            {"name": "dwa", "label": "dwa_a", "params_file": "configs/methods/dwa_default.yaml"},
            {"name": "dwa", "label": "dwa_b", "params": {"predict_time": 3.0}},
        ],
        root,
    )
    assert [m["label"] for m in ms] == ["goal_seeker", "dwa_a", "dwa_b"]
    assert ms[1]["params"]["predict_time"] == 2.0 and ms[2]["params"]["predict_time"] == 3.0
    assert ms[2]["params"]["v_res"] == 0.05                           # 没给 params_file 时用默认文件
    with pytest.raises(ValueError, match="label"):
        resolve_methods([{"name": "dwa"}, {"name": "dwa"}], root)
    with pytest.raises(KeyError):
        resolve_methods([{"name": "no_such_method"}], root)


@pytest.mark.parametrize("name", ["smoke", "main", "param", "multi_r2", "multi_r4", "multi_r8", "multi2_r2", "multi2_r4", "multi2_r8", "tune_dwa_multi"])
def test_experiment_configs_parse(root, name):
    c, _ = load_config(root / "configs" / "experiments" / f"{name}.yaml")
    assert c["name"] == name and c["split"] in ("sample", "test", "tune")
    assert c["methods"] and c["scenes"]
