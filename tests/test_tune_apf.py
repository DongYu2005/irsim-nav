from __future__ import annotations

import json

import pandas as pd
import pytest

from scripts import tune_apf as tune


def synthetic_results(points, scenes, success_rule, time_rule=None) -> pd.DataFrame:
    # 只构造排名所需列，单元测试不启动 IR-SIM。
    records = []
    for i, point in enumerate(points):
        params = tune.params_for_point(point, tune.load_base_params())
        for scene in scenes:
            success = success_rule(i, scene)
            records.append({
                "method_params": json.dumps(params),
                "point": point,
                "scene_id": scene["scene_id"],
                "end_reason": "success" if success else "timeout",
                "completion_time": (time_rule or (lambda _i: 20.0))(i) if success else None,
                "n_clipped": 0,
            })
    return pd.DataFrame(records)


def test_coarse_and_fine_grids_are_complete_and_deterministic():
    coarse = tune.coarse_grid()
    assert len(coarse) == 81
    assert len(set(coarse)) == 81
    assert tune.DEFAULT_POINT in coarse
    assert coarse == tune.coarse_grid()

    fine = tune.fine_grid(tune.DEFAULT_POINT)
    assert len(fine) == 81
    assert tune.DEFAULT_POINT in fine
    assert all(min(point.as_tuple()) > 0 for point in fine)

    nearby = tune.GridPoint(d0=1.5, ratio=0.5, k_w=2.0, k_v=1.25)
    other = tune.fine_grid(nearby)
    assert len(set(fine) | set(other)) < len(fine) + len(other)


def test_candidate_params_keep_fixed_values_and_labels_unique():
    base = tune.load_base_params()
    params = tune.params_for_point(tune.GridPoint(1.25, 0.75, 2.5, 0.75), base)
    assert params == {
        "k_att": 1.0,
        "k_rep": 0.75,
        "d0": 1.25,
        "d_switch": 2.0,
        "k_v": 0.75,
        "k_w": 2.5,
        "F_eps": 0.05,
        "rho_min": 0.05,
    }
    config = tune.make_config("check", [tune.DEFAULT_POINT, tune.GridPoint(1.0, 0.25, 1.0, 0.5)], base)
    assert config["split"] == "tune"
    assert config["scenes"] == ["scenes/tune/*.yaml"]
    assert config["save_traj"] is False
    assert len({method["label"] for method in config["methods"]}) == 2


def test_five_folds_rotate_every_scene_once():
    scenes = tune.load_tune_scenes()
    folds = tune.make_folds(scenes)
    assert len(folds) == 5
    validated = []
    for fold in folds:
        assert len(fold.training) == 12
        assert len(fold.validation) == 3
        assert set(fold.training).isdisjoint(fold.validation)
        types = {next(s["scene_type"] for s in scenes if s["scene_id"] == scene_id) for scene_id in fold.validation}
        assert types == set(tune.SCENE_TYPES)
        validated.extend(fold.validation)
    assert len(validated) == len(set(validated)) == 15


def test_fold_shortlist_cannot_use_validation_success():
    scenes = tune.load_tune_scenes()
    fold = tune.make_folds(scenes)[0]
    scene_types = {s["scene_id"]: s["scene_type"] for s in scenes}
    points = tune.coarse_grid()[:10]

    # 最后一个候选只在验证场景成功；若信息泄漏，它会错误进入短名单。
    df = synthetic_results(
        points,
        scenes,
        lambda i, scene: i < 9 or scene["scene_id"] in fold.validation,
    )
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
        selections.append({
            "fold": fold,
            "training": table,
            "shortlist": table,
            "validation": pd.DataFrame(),
        })
    regions = tune.stable_regions(grid, selections)
    assert len(regions) == 1
    assert regions[0]["center"] == center
    assert set(neighbors).issubset(regions[0]["nodes"])


def test_final_selection_is_deterministic_and_keeps_default_baseline():
    scenes = tune.load_tune_scenes()
    folds = tune.make_folds(scenes)
    scene_types = {s["scene_id"]: s["scene_type"] for s in scenes}
    candidate = tune.GridPoint(1.25, 0.5, 2.0, 1.0)
    points = [tune.DEFAULT_POINT, candidate]
    df = synthetic_results(points, scenes, lambda _i, _scene: True, lambda i: 20.0 if i == 0 else 10.0)

    best_a, ranking_a, _ = tune.choose_final(df, scenes, folds, scene_types)
    best_b, ranking_b, _ = tune.choose_final(df, scenes, folds, scene_types)
    assert best_a == best_b == candidate
    pd.testing.assert_frame_equal(ranking_a, ranking_b)
    assert tune.DEFAULT_POINT in set(ranking_a["point"])


def test_existing_cache_must_match_the_complete_experiment_config(tmp_path):
    out_dir = tmp_path / "results/tune_apf_cache"
    out_dir.mkdir(parents=True)
    (out_dir / "runs.csv").write_text("", encoding="utf-8")
    (out_dir / "env.json").write_text(json.dumps({
        "n_rows": 1,
        "n_errors": 0,
        "config": {"split": "test"},
    }), encoding="utf-8")

    # 同名旧结果若配置不同必须拒绝复用，不能靠行数相同蒙混通过。
    with pytest.raises(ValueError, match="配置不一致"):
        tune.ensure_experiment(
            "tune_apf_cache",
            [tune.DEFAULT_POINT],
            tune.load_base_params(),
            ["scenes/tune/random_tune_1000.yaml"],
            workers=1,
            save_traj=False,
            expected_episodes=1,
            root=tmp_path,
        )
