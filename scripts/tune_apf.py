"""APF 专属五折粗筛与多区域细调工具。"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from dataclasses import asdict, dataclass
from itertools import product
from pathlib import Path
from typing import Sequence

import pandas as pd
import yaml

os.environ.setdefault("MPLBACKEND", "Agg")

from nav.runner import run_batch  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
SCENE_TYPES = ("random", "u_shape", "narrow")
FOLD_SEEDS = (1000, 1001, 1002, 1003, 1004)
PARAM_NAMES = ("d0", "ratio", "k_w", "k_v")
DEFAULT_POINT_VALUES = (1.5, 0.5, 2.0, 1.0)
COARSE_VALUES = (
    (1.0, 1.5, 2.0),
    (0.25, 0.5, 1.0),
    (1.0, 2.0, 3.0),
    (0.5, 1.0, 1.5),
)


@dataclass(frozen=True, order=True)
class GridPoint:
    d0: float
    ratio: float
    k_w: float
    k_v: float

    def as_tuple(self) -> tuple[float, float, float, float]:
        return (self.d0, self.ratio, self.k_w, self.k_v)


@dataclass(frozen=True)
class Fold:
    seed: int
    training: tuple[str, ...]
    validation: tuple[str, ...]


def make_point(values: Sequence[float]) -> GridPoint:
    # 统一舍入，避免不同细调区域因浮点尾数产生重复候选。
    return GridPoint(*(round(float(v), 10) for v in values))


DEFAULT_POINT = GridPoint(*DEFAULT_POINT_VALUES)


def coarse_grid() -> list[GridPoint]:
    return sorted({make_point(values) for values in product(*COARSE_VALUES)})


def fine_grid(center: GridPoint) -> list[GridPoint]:
    axes = (
        (center.d0 - 0.25, center.d0, center.d0 + 0.25),
        (center.ratio * 0.75, center.ratio, center.ratio * 1.25),
        (center.k_w - 0.5, center.k_w, center.k_w + 0.5),
        (center.k_v - 0.25, center.k_v, center.k_v + 0.25),
    )
    points = {make_point(values) for values in product(*axes)}
    return sorted(p for p in points if min(p.as_tuple()) > 0.0)


def load_base_params(root: Path = ROOT) -> dict:
    path = root / "configs/methods/apf_default.yaml"
    with path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def params_for_point(point: GridPoint, base_params: dict) -> dict:
    # k_att 固定为 1，ratio 直接对应实际 k_rep，其余数值保护参数保持默认。
    params = dict(base_params)
    params.update({
        "k_att": 1.0,
        "k_rep": point.ratio,
        "d0": point.d0,
        "k_w": point.k_w,
        "k_v": point.k_v,
    })
    return params


def point_from_params(params: dict) -> GridPoint:
    if float(params["k_att"]) == 0.0:
        raise ValueError("k_att 不能为零")
    return make_point((
        params["d0"],
        float(params["k_rep"]) / float(params["k_att"]),
        params["k_w"],
        params["k_v"],
    ))


def make_config(
    name: str,
    points: Sequence[GridPoint],
    base_params: dict,
    scenes: Sequence[str] | None = None,
    workers: int = 4,
    save_traj: bool = False,
    labels: Sequence[str] | None = None,
) -> dict:
    labels = labels or [f"c{i:04d}" for i in range(len(points))]
    if len(labels) != len(points) or len(set(labels)) != len(labels):
        raise ValueError("候选 label 必须数量匹配且互不重复")
    methods = [
        {
            "name": "apf",
            "label": label,
            "params_file": "configs/methods/apf_default.yaml",
            "params": params_for_point(point, base_params),
        }
        for label, point in zip(labels, points)
    ]
    return {
        "name": name,
        "scenes": list(scenes or ["scenes/tune/*.yaml"]),
        "split": "tune",
        "methods": methods,
        "sensing_radius": None,
        "max_time": 120,
        "workers": workers,
        "save_traj": save_traj,
    }


def load_tune_scenes(root: Path = ROOT) -> list[dict]:
    scenes = []
    for path in sorted((root / "scenes/tune").glob("*.meta.json")):
        with path.open("r", encoding="utf-8") as f:
            meta = json.load(f)
        scenes.append({
            "scene_id": meta["scene_id"],
            "scene_type": meta["scene_type"],
            "split": meta["split"],
            "seed": int(meta["seed"]),
            "n_robots": int(meta["n_robots"]),
        })
    if len(scenes) != 15:
        raise ValueError(f"tune 场景应为 15 个，实际为 {len(scenes)}")
    if any(s["split"] != "tune" or s["n_robots"] != 1 for s in scenes):
        raise ValueError("调参只接受 split=tune 的单车场景")
    for scene_type in SCENE_TYPES:
        seeds = sorted(s["seed"] for s in scenes if s["scene_type"] == scene_type)
        if seeds != list(FOLD_SEEDS):
            raise ValueError(f"{scene_type} 场景种子应为 {FOLD_SEEDS}，实际为 {seeds}")
    return sorted(scenes, key=lambda s: s["scene_id"])


def make_folds(scenes: Sequence[dict]) -> list[Fold]:
    all_ids = {s["scene_id"] for s in scenes}
    folds = []
    for seed in FOLD_SEEDS:
        validation = tuple(sorted(
            s["scene_id"] for s in scenes if s["seed"] == seed
        ))
        if len(validation) != 3:
            raise ValueError(f"种子 {seed} 的验证场景应为 3 个")
        types = {s["scene_type"] for s in scenes if s["seed"] == seed}
        if types != set(SCENE_TYPES):
            raise ValueError(f"种子 {seed} 的验证折必须包含三类场景")
        training = tuple(sorted(all_ids - set(validation)))
        folds.append(Fold(seed=seed, training=training, validation=validation))
    validated = [scene_id for fold in folds for scene_id in fold.validation]
    if len(validated) != len(set(validated)) or set(validated) != all_ids:
        raise ValueError("五折验证集必须互不重叠且覆盖全部 tune 场景")
    return folds


def ensure_experiment(
    name: str,
    points: Sequence[GridPoint],
    base_params: dict,
    scenes: Sequence[str] | None,
    workers: int,
    save_traj: bool,
    expected_episodes: int,
    root: Path = ROOT,
    labels: Sequence[str] | None = None,
) -> Path:
    out_dir = root / "results" / name
    csv_path = out_dir / "runs.csv"
    env_path = out_dir / "env.json"
    config = make_config(name, points, base_params, scenes, workers, save_traj, labels)
    if csv_path.is_file() and env_path.is_file():
        with env_path.open("r", encoding="utf-8") as f:
            env = json.load(f)
        if env.get("n_rows") != expected_episodes or env.get("n_errors") != 0:
            raise ValueError(f"已有结果 {name} 不完整或包含错误，请保留并更换实验名")
        # 同名目录只有在完整配置一致时才能复用，避免误读旧网格或旧场景结果。
        if env.get("config") != config:
            raise ValueError(f"已有结果 {name} 的实验配置不一致，请保留并更换实验名")
        return csv_path
    if out_dir.exists() and any(out_dir.iterdir()):
        raise FileExistsError(f"结果目录 {out_dir} 已存在，不能覆盖或断点续跑")
    return run_batch(config, root=root, workers=workers, overwrite=False)


def read_results(paths: Sequence[Path]) -> pd.DataFrame:
    frames = []
    for path in paths:
        frame = pd.read_csv(path, encoding="utf-8")
        frame["source_csv"] = str(path)
        frames.append(frame)
    if not frames:
        return pd.DataFrame()
    df = pd.concat(frames, ignore_index=True)
    df["point"] = df["method_params"].map(lambda text: point_from_params(json.loads(text)))
    keys = [(row.point, row.scene_id) for row in df.itertuples()]
    if len(keys) != len(set(keys)):
        raise ValueError("结果缓存中存在重复的 (参数, scene_id)，请先检查来源")
    return df


def validate_results(
    df: pd.DataFrame,
    expected_points: Sequence[GridPoint],
    scene_ids: Sequence[str],
) -> None:
    expected = {(point, scene_id) for point in expected_points for scene_id in scene_ids}
    actual = {(row.point, row.scene_id) for row in df.itertuples()}
    if actual != expected or len(df) != len(expected):
        raise ValueError(f"结果行列不完整：期望 {len(expected)} 行，实际 {len(df)} 行")
    invalid = (df["end_reason"] == "error") | (df["n_clipped"].fillna(0) != 0)
    if invalid.any():
        raise ValueError(f"结果包含 {int(invalid.sum())} 个 error 或动作裁剪回合")


def rank_candidates(
    df: pd.DataFrame,
    scene_ids: Sequence[str],
    scene_types: dict[str, str],
) -> pd.DataFrame:
    # 调用者按折传 scene_ids，训练排名因此无法读取验证场景。
    subset = df[df["scene_id"].isin(scene_ids)]
    expected_ids = set(scene_ids)
    records = []
    for point, group in subset.groupby("point", sort=False):
        if set(group["scene_id"]) != expected_ids or len(group) != len(scene_ids):
            raise ValueError(f"候选 {point} 在指定折中的场景不完整")
        success_by_type = {}
        for scene_type in SCENE_TYPES:
            ids = {scene_id for scene_id in scene_ids if scene_types[scene_id] == scene_type}
            rows = group[group["scene_id"].isin(ids)]
            success_by_type[scene_type] = float((rows["end_reason"] == "success").mean())
        success = group["end_reason"] == "success"
        completion = pd.to_numeric(group["completion_time"], errors="coerce")
        time_penalty = float(np_where_success(success, completion, 120.0).mean())
        errors = int((group["end_reason"] == "error").sum())
        clipped = int(group["n_clipped"].fillna(0).sum())
        records.append({
            "point": point,
            **{f"success_{name}": value for name, value in success_by_type.items()},
            "success_macro": sum(success_by_type.values()) / len(SCENE_TYPES),
            "worst_type_success": min(success_by_type.values()),
            "collision_rate": float((group["end_reason"] == "collision").mean()),
            "time_penalty": time_penalty,
            "errors": errors,
            "clipped": clipped,
            "valid": errors == 0 and clipped == 0,
        })
    if not records:
        return pd.DataFrame()
    ranked = pd.DataFrame(records)
    ranked = ranked.sort_values(
        by=["valid", "success_macro", "worst_type_success", "collision_rate", "time_penalty", "point"],
        ascending=[False, False, False, True, True, True],
    ).reset_index(drop=True)
    ranked["rank"] = ranked.index + 1
    return ranked


def np_where_success(success: pd.Series, completion: pd.Series, failure_time: float) -> pd.Series:
    # 失败统一记 max_time，避免只统计成功样本造成时间指标失真。
    return completion.where(success, failure_time).fillna(failure_time)


def fold_selections(
    df: pd.DataFrame,
    folds: Sequence[Fold],
    scene_types: dict[str, str],
) -> list[dict]:
    selections = []
    for fold in folds:
        training = rank_candidates(df, fold.training, scene_types)
        eligible = training[training["valid"]]
        k = min(len(eligible), max(9, math.ceil(len(training) * 0.10)))
        shortlist = eligible.head(k).copy()
        validation = rank_candidates(df, fold.validation, scene_types)
        points = set(shortlist["point"])
        validation = validation[validation["point"].isin(points)].copy()
        selections.append({
            "fold": fold,
            "training": training,
            "shortlist": shortlist,
            "validation": validation,
        })
    return selections


def selection_counts(points: Sequence[GridPoint], selections: Sequence[dict]) -> dict[GridPoint, int]:
    counts = {point: 0 for point in points}
    for selection in selections:
        for point in selection["shortlist"]["point"]:
            counts[point] = counts.get(point, 0) + 1
    return counts


def grid_neighbors(point: GridPoint, grid: Sequence[GridPoint]) -> set[GridPoint]:
    axes = [sorted({getattr(p, name) for p in grid}) for name in PARAM_NAMES]
    indices = [{value: i for i, value in enumerate(axis)} for axis in axes]
    point_index = tuple(indices[i][getattr(point, name)] for i, name in enumerate(PARAM_NAMES))
    neighbors = set()
    for other in grid:
        if other == point:
            continue
        other_index = tuple(indices[i][getattr(other, name)] for i, name in enumerate(PARAM_NAMES))
        if sum(abs(a - b) for a, b in zip(point_index, other_index)) == 1:
            neighbors.add(other)
    return neighbors


def average_training_rank(point: GridPoint, selections: Sequence[dict]) -> float:
    ranks = []
    for selection in selections:
        rows = selection["training"]
        matched = rows[rows["point"] == point]
        if not matched.empty:
            ranks.append(float(matched.iloc[0]["rank"]))
    return sum(ranks) / len(ranks) if ranks else math.inf


def region_medoid(nodes: set[GridPoint], grid: Sequence[GridPoint], selections: Sequence[dict]) -> GridPoint:
    axes = [sorted({getattr(p, name) for p in grid}) for name in PARAM_NAMES]
    index_maps = [{value: i for i, value in enumerate(axis)} for axis in axes]

    def index(point: GridPoint) -> tuple[int, int, int, int]:
        return tuple(index_maps[i][getattr(point, name)] for i, name in enumerate(PARAM_NAMES))

    def distance(a: GridPoint, b: GridPoint) -> int:
        return sum(abs(x - y) for x, y in zip(index(a), index(b)))

    return min(nodes, key=lambda p: (
        sum(distance(p, other) for other in nodes),
        average_training_rank(p, selections),
        p.as_tuple(),
    ))


def stable_regions(grid: Sequence[GridPoint], selections: Sequence[dict]) -> list[dict]:
    counts = selection_counts(grid, selections)
    centers = []
    for point in grid:
        neighbors = grid_neighbors(point, grid)
        if counts[point] >= 4 and sum(counts[n] >= 3 for n in neighbors) >= 2:
            centers.append(point)
    regions = []
    for center in centers:
        nodes = {center} | {
            n for n in grid_neighbors(center, grid) if counts[n] >= 3
        }
        merged = set(nodes)
        kept = []
        for existing in regions:
            if merged & existing:
                merged |= existing
            else:
                kept.append(existing)
        kept.append(merged)
        regions = kept
    decorated = []
    for nodes in regions:
        center_count = sum(node in centers for node in nodes)
        support = sum(counts[node] for node in nodes)
        avg_rank = sum(average_training_rank(node, selections) for node in nodes) / len(nodes)
        decorated.append({
            "nodes": nodes,
            "center": region_medoid(nodes, grid, selections),
            "center_count": center_count,
            "support": support,
            "average_rank": avg_rank,
        })
    decorated.sort(key=lambda r: (
        -r["center_count"],
        -r["support"],
        r["average_rank"],
        tuple(sorted(r["nodes"])),
    ))
    return decorated[:3]


def point_json(point: GridPoint) -> dict:
    return asdict(point)


def fold_json(selections: Sequence[dict]) -> list[dict]:
    return [{
        "seed": selection["fold"].seed,
        "training": list(selection["fold"].training),
        "validation": list(selection["fold"].validation),
        "shortlist": [point_json(p) for p in selection["shortlist"]["point"]],
        "validation_success": [
            {"point": point_json(row.point), "success_macro": row.success_macro}
            for row in selection["validation"].itertuples()
        ],
    } for selection in selections]


def write_json(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="\n") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
        f.write("\n")


def script_sha256() -> str:
    return hashlib.sha256(Path(__file__).read_bytes()).hexdigest()


def scene_metadata(root: Path = ROOT) -> tuple[list[dict], list[Fold], dict[str, str]]:
    scenes = load_tune_scenes(root)
    folds = make_folds(scenes)
    scene_types = {s["scene_id"]: s["scene_type"] for s in scenes}
    return scenes, folds, scene_types


def run_coarse(workers: int, root: Path = ROOT) -> Path:
    scenes, folds, scene_types = scene_metadata(root)
    points = coarse_grid()
    base = load_base_params(root)
    scene_ids = [s["scene_id"] for s in scenes]
    csv_path = ensure_experiment(
        "tune_apf_coarse", points, base, None, workers, False,
        len(points) * len(scenes), root,
    )
    df = read_results([csv_path])
    validate_results(df, points, scene_ids)
    selections = fold_selections(df, folds, scene_types)
    regions = stable_regions(points, selections)
    data = {
        "script_sha256": script_sha256(),
        "folds": fold_json(selections),
        "regions": [{
            "center": point_json(region["center"]),
            "nodes": [point_json(p) for p in sorted(region["nodes"])],
            "center_count": region["center_count"],
            "support": region["support"],
        } for region in regions],
    }
    out = csv_path.parent / "selection.json"
    write_json(out, data)
    print(f"粗筛完成：{len(points)} 组参数，{len(regions)} 个稳定区域 -> {out}")
    return out


def load_region_centers(path: Path) -> list[GridPoint]:
    with path.open("r", encoding="utf-8") as f:
        data = json.load(f)
    return [make_point(tuple(region["center"][name] for name in PARAM_NAMES)) for region in data["regions"]]


def run_fine(workers: int, root: Path = ROOT) -> Path:
    scenes, folds, scene_types = scene_metadata(root)
    coarse_csv = root / "results/tune_apf_coarse/runs.csv"
    coarse_selection = coarse_csv.parent / "selection.json"
    centers = load_region_centers(coarse_selection)
    # 数据可能只形成一个稳定盆地；允许单区域细调，但无稳定区域时仍停止。
    if not centers:
        raise RuntimeError("粗筛没有稳定区域，请先汇报，不能降低阈值硬凑区域")
    fine_points = sorted({p for center in centers for p in fine_grid(center)})
    coarse_df = read_results([coarse_csv])
    existing = set(coarse_df["point"])
    missing = [p for p in fine_points if p not in existing]
    fine_csv = root / "results/tune_apf_fine/runs.csv"
    if missing:
        fine_csv = ensure_experiment(
            "tune_apf_fine", missing, load_base_params(root), None, workers, False,
            len(missing) * len(scenes), root,
        )
        fine_df = read_results([fine_csv])
        validate_results(fine_df, missing, [s["scene_id"] for s in scenes])
        combined = read_results([coarse_csv, fine_csv])
    else:
        combined = coarse_df
    selections = fold_selections(combined, folds, scene_types)
    data = {
        "script_sha256": script_sha256(),
        "region_centers": [point_json(p) for p in centers],
        "new_candidates": len(missing),
        "folds": fold_json(selections),
    }
    out = root / "results/tune_apf_fine/selection.json"
    write_json(out, data)
    print(f"细调完成：{len(centers)} 个区域，新增 {len(missing)} 组候选 -> {out}")
    return out


def choose_final(
    df: pd.DataFrame,
    scenes: Sequence[dict],
    folds: Sequence[Fold],
    scene_types: dict[str, str],
) -> tuple[GridPoint, pd.DataFrame, list[dict]]:
    selections = fold_selections(df, folds, scene_types)
    counts = selection_counts(sorted(set(df["point"])), selections)
    scene_ids = [s["scene_id"] for s in scenes]
    overall = rank_candidates(df, scene_ids, scene_types)
    worst_fold = {}
    for fold in folds:
        ranked = rank_candidates(df, fold.validation, scene_types)
        for row in ranked.itertuples():
            value = float(row.success_macro)
            worst_fold[row.point] = min(value, worst_fold.get(row.point, math.inf))
    overall["fold_count"] = overall["point"].map(counts)
    overall["worst_fold_success"] = overall["point"].map(worst_fold)
    default_rows = overall[overall["point"] == DEFAULT_POINT]
    if len(default_rows) != 1:
        raise ValueError("候选集合必须包含默认参数")
    default = default_rows.iloc[0]
    eligible = overall[
        overall["valid"]
        & ((overall["fold_count"] >= 3) | (overall["point"] == DEFAULT_POINT))
        & (overall["success_macro"] >= float(default["success_macro"]) - 1e-12)
    ].copy()
    for scene_type in SCENE_TYPES:
        column = f"success_{scene_type}"
        eligible = eligible[eligible[column] >= float(default[column]) - 1e-12]
    if eligible.empty:
        eligible = default_rows.copy()
    eligible = eligible.sort_values(
        by=[
            "success_macro", "worst_type_success", "fold_count", "worst_fold_success",
            "collision_rate", "time_penalty", "point",
        ],
        ascending=[False, False, False, False, True, True, True],
    ).reset_index(drop=True)
    best = eligible.iloc[0]["point"]
    return best, eligible, selections


def run_select(root: Path = ROOT) -> Path:
    scenes, folds, scene_types = scene_metadata(root)
    paths = [root / "results/tune_apf_coarse/runs.csv"]
    fine_csv = root / "results/tune_apf_fine/runs.csv"
    if fine_csv.is_file():
        paths.append(fine_csv)
    df = read_results(paths)
    best, ranked, selections = choose_final(df, scenes, folds, scene_types)
    base = load_base_params(root)
    tuned = params_for_point(best, base)
    out = root / "configs/methods/apf_tuned.yaml"
    with out.open("w", encoding="utf-8", newline="\n") as f:
        f.write("# 由五折粗筛与稳定区域细调产生；仅使用 split=tune。\n")
        yaml.safe_dump(tuned, f, sort_keys=False, allow_unicode=True)
    write_json(root / "results/tune_apf_fine/final_selection.json", {
        "script_sha256": script_sha256(),
        "best": point_json(best),
        "params": tuned,
        "folds": fold_json(selections),
        "ranking": [{
            "point": point_json(row.point),
            "success_macro": row.success_macro,
            "worst_type_success": row.worst_type_success,
            "fold_count": int(row.fold_count),
            "worst_fold_success": row.worst_fold_success,
            "collision_rate": row.collision_rate,
            "time_penalty": row.time_penalty,
        } for row in ranked.itertuples()],
    })
    print(f"最终参数：{best} -> {out}")
    return out


def run_confirm(workers: int, save_traj: bool, root: Path = ROOT) -> Path:
    scenes = load_tune_scenes(root)
    base = load_base_params(root)
    tuned_path = root / "configs/methods/apf_tuned.yaml"
    with tuned_path.open("r", encoding="utf-8") as f:
        tuned = yaml.safe_load(f)
    points = [DEFAULT_POINT, point_from_params(tuned)]
    labels = ["default", "tuned"]
    return ensure_experiment(
        "tune_apf_confirm", points, base, None, workers, save_traj,
        2 * len(scenes), root, labels,
    )


def run_smoke(root: Path = ROOT) -> Path:
    scenes, folds, _ = scene_metadata(root)
    validation = set(folds[0].validation)
    patterns = [
        f"scenes/tune/{s['scene_id']}.yaml"
        for s in scenes if s["scene_id"] in validation
    ]
    points = [DEFAULT_POINT, GridPoint(1.0, 0.25, 1.0, 0.5)]
    csv_path = ensure_experiment(
        "tune_apf_smoke", points, load_base_params(root), patterns, 1, False,
        2 * len(patterns), root,
    )
    df = read_results([csv_path])
    scene_ids = [Path(pattern).stem for pattern in patterns]
    validate_results(df, points, scene_ids)
    print(f"smoke 通过：{len(df)} 个回合，无 error、无动作裁剪 -> {csv_path}")
    return csv_path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("coarse", "fine"):
        command = sub.add_parser(name)
        command.add_argument("--workers", type=int, default=4)
    sub.add_parser("select")
    confirm = sub.add_parser("confirm")
    confirm.add_argument("--workers", type=int, default=1)
    confirm.add_argument("--save-traj", action="store_true")
    sub.add_parser("smoke")
    args = parser.parse_args()
    if args.command == "coarse":
        run_coarse(args.workers)
    elif args.command == "fine":
        run_fine(args.workers)
    elif args.command == "select":
        run_select()
    elif args.command == "confirm":
        run_confirm(args.workers, args.save_traj)
    elif args.command == "smoke":
        run_smoke()


if __name__ == "__main__":
    main()
