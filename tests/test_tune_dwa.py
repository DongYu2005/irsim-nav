from __future__ import annotations

import json

import numpy as np
import pandas as pd
import pytest

from scripts import tune_dwa as tune


def synthetic_results(points, scenes, success_rule, zero_lock_rule=None, time_rule=None) -> pd.DataFrame:
    # 合成排名所需字段，不在单元测试中启动 IR-SIM。
    records = []
    for i, point in enumerate(points):
        for scene in scenes:
            success = success_rule(i, scene)
            zero_lock = zero_lock_rule(i, scene) if zero_lock_rule else False
            records.append({
                "point": point,
                "scene_id": scene["scene_id"],
                "scene_type": scene["scene_type"],
                "end_reason": "success" if success else "timeout",
                "completion_time": (time_rule or (lambda _i: 20.0))(i) if success else None,
                "n_clipped": 0,
                "min_clearance": 0.2,
                "cost_zero_lock": zero_lock,
                "infeasible_stop": False,
                "stall": zero_lock,
                "moving_timeout": not success and not zero_lock,
            })
    return pd.DataFrame(records)


def write_synthetic_episode(tmp_path, *, moving=False, stuck=False):
    traj_dir = tmp_path / "traj"
    traj_dir.mkdir(parents=True)
    path = traj_dir / "case.npz"
    steps = 100
    t = np.arange(steps + 1, dtype=float) * 0.1
    x = t * 0.1 if moving else np.zeros(steps + 1)
    v_cmd = np.full(steps + 1, 0.5 if moving else 0.0)
    if not moving:
        v_cmd[:5] = 0.5
    v_cmd[-1] = np.nan
    w_cmd = np.zeros(steps + 1)
    w_cmd[-1] = np.nan
    np.savez(
        path,
        t=t,
        x=x,
        y=np.zeros(steps + 1),
        theta=np.zeros(steps + 1),
        v_cmd=v_cmd,
        w_cmd=w_cmd,
        v=np.nan_to_num(v_cmd),
        w=np.nan_to_num(w_cmd),
        decision_ms=np.zeros(steps + 1),
        clipped=np.zeros(steps + 1),
    )
    debug = [{
        "step": i,
        "t": round(float(t[i]), 6),
        "stuck": stuck,
        "n_candidates": 10,
        "n_valid": 0 if stuck else 10,
    } for i in range(steps)]
    path.with_suffix(".debug.jsonl").write_text(
        "".join(json.dumps(row) + "\n" for row in debug),
        encoding="utf-8",
    )
    return pd.Series({
        "source_csv": str(tmp_path / "runs.csv"),
        "traj_file": "traj/case.npz",
        "end_reason": "timeout",
    })


def test_coarse_and_fine_grids_match_preregistered_sizes():
    coarse = tune.coarse_grid()
    assert len(coarse) == 144
    assert len(set(coarse)) == 144
    assert tune.DEFAULT_POINT in coarse
    assert coarse == tune.coarse_grid()

    fine = tune.fine_grid(tune.DEFAULT_POINT)
    assert len(fine) == 81
    assert tune.DEFAULT_POINT in fine
    assert all(min(point.as_tuple()) > 0 for point in fine)


def test_candidate_params_freeze_kinematics_and_safety_margin():
    base = tune.load_base_params()
    point = tune.GridPoint(0.25, 1.5, 1.5, 0.75)
    params = tune.params_for_point(point, base)
    assert len(params) == 11
    assert params["heading_gain"] == 1.0
    assert params["clearance_gain"] == 0.25
    assert params["velocity_gain"] == 1.5
    assert params["predict_time"] == 1.5
    assert params["clearance_cap"] == 0.75
    assert params["max_accel"] == 1.0
    assert params["max_dyaw"] == 3.0
    assert params["v_res"] == 0.05
    assert params["w_res"] == 0.1
    assert params["dt"] == 0.1
    assert params["safety_margin"] == 0.05


def test_five_folds_rotate_every_tune_scene_once():
    scenes = tune.load_tune_scenes()
    folds = tune.make_folds(scenes)
    validated = []
    for fold in folds:
        assert len(fold.training) == 12
        assert len(fold.validation) == 3
        assert set(fold.training).isdisjoint(fold.validation)
        types = {next(s["scene_type"] for s in scenes if s["scene_id"] == scene_id) for scene_id in fold.validation}
        assert types == set(tune.SCENE_TYPES)
        validated.extend(fold.validation)
    assert len(validated) == len(set(validated)) == 15


def test_episode_diagnostics_distinguish_zero_lock_infeasible_and_motion(tmp_path):
    stopped = tune.episode_diagnostics(write_synthetic_episode(tmp_path / "stopped"))
    assert stopped["trailing_zero_steps"] == 95
    assert stopped["cost_zero_lock"] is True
    assert stopped["infeasible_stop"] is False
    assert stopped["stall"] is True

    infeasible = tune.episode_diagnostics(write_synthetic_episode(tmp_path / "infeasible", stuck=True))
    assert infeasible["cost_zero_lock"] is False
    assert infeasible["infeasible_stop"] is True

    moving = tune.episode_diagnostics(write_synthetic_episode(tmp_path / "moving", moving=True))
    assert moving["trailing_zero_steps"] == 0
    assert moving["cost_zero_lock"] is False
    assert moving["stall"] is False
    assert moving["moving_timeout"] is True
    assert moving["last_10s_displacement"] == pytest.approx(1.0)


def test_fold_shortlist_cannot_use_validation_success():
    scenes = tune.load_tune_scenes()
    fold = tune.make_folds(scenes)[0]
    scene_types = {s["scene_id"]: s["scene_type"] for s in scenes}
    points = tune.coarse_grid()[:10]

    # 最后一组只在验证场景成功，训练短名单不能因此选中它。
    df = synthetic_results(points, scenes, lambda i, scene: i < 9 or scene["scene_id"] in fold.validation)
    selection = tune.fold_selections(df, [fold], scene_types)[0]
    assert len(selection["shortlist"]) == 9
    assert points[-1] not in set(selection["shortlist"]["point"])
    assert points[-1] not in set(selection["validation"]["point"])


def test_stable_region_requires_cross_fold_and_neighbor_support():
    scenes = tune.load_tune_scenes()
    folds = tune.make_folds(scenes)
    grid = tune.coarse_grid()
    center = tune.DEFAULT_POINT
    neighbors = sorted(tune.grid_neighbors(center, grid))[:2]
    selections = []
    for i, fold in enumerate(folds):
        shortlisted = ([center] if i < 4 else []) + (neighbors if i < 3 else [])
        table = pd.DataFrame({"point": shortlisted, "rank": range(1, len(shortlisted) + 1)})
        selections.append({"fold": fold, "training": table, "shortlist": table, "validation": pd.DataFrame()})
    regions = tune.stable_regions(grid, selections)
    assert len(regions) == 1
    assert regions[0]["center"] == center
    assert set(neighbors).issubset(regions[0]["nodes"])


def test_final_selection_is_deterministic_and_rejects_more_zero_locks():
    scenes = tune.load_tune_scenes()
    folds = tune.make_folds(scenes)
    scene_types = {s["scene_id"]: s["scene_type"] for s in scenes}
    candidate = tune.GridPoint(0.25, 1.0, 2.0, 1.0)
    points = [tune.DEFAULT_POINT, candidate]
    df = synthetic_results(points, scenes, lambda _i, _scene: True, time_rule=lambda i: 20.0 if i == 0 else 10.0)

    best_a, ranking_a, _ = tune.choose_final(df, scenes, folds, scene_types, 0.05)
    best_b, ranking_b, _ = tune.choose_final(df, scenes, folds, scene_types, 0.05)
    assert best_a == best_b == candidate
    pd.testing.assert_frame_equal(ranking_a, ranking_b)

    # 即使成功率相同，代价型零锁多于默认值的候选也不能胜出。
    df.loc[df["point"] == candidate, "cost_zero_lock"] = True
    best, _, _ = tune.choose_final(df, scenes, folds, scene_types, 0.05)
    assert best == tune.DEFAULT_POINT


def test_existing_cache_must_match_complete_config(tmp_path):
    out_dir = tmp_path / "results/tune_dwa_cache"
    out_dir.mkdir(parents=True)
    (out_dir / "runs.csv").write_text("", encoding="utf-8")
    (out_dir / "env.json").write_text(json.dumps({
        "n_rows": 1,
        "n_errors": 0,
        "config": {"split": "test"},
    }), encoding="utf-8")
    with pytest.raises(ValueError, match="配置不一致"):
        tune.ensure_experiment(
            "tune_dwa_cache",
            [tune.DEFAULT_POINT],
            tune.load_base_params(),
            ["scenes/tune/random_tune_1000.yaml"],
            workers=1,
            save_traj=True,
            expected_episodes=1,
            root=tmp_path,
        )
