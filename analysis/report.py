"""Rebuild analysis from recorded CSVs and matched offline replays."""

import json
from pathlib import Path

import pandas as pd

from .classify_fail import classify, displacement
from .plot_param import plot_param_curve
from .plot_traj import plot_trajectories
from .summary import aggregate


def build(root):
    out = Path("docs/analysis")
    out.mkdir(parents=True, exist_ok=True)
    for name, key in [("main", None), ("param", "d0"), ("param_dwa", "clearance_gain")]:
        csv = Path("results") / name / "runs.csv"
        replay = root / name
        raw = pd.read_csv(csv, dtype={"git_commit": str}, encoding="utf-8")
        labels = classify(replay / "runs.csv")
        cols = [
            "run_id",
            "robot_id",
            "method",
            "method_params",
            "scene_id",
            "end_reason",
            "steps",
            "success",
            "sim_time",
            "path_length",
            "min_clearance",
            "completion_time",
            "traj_file",
        ]
        pd.testing.assert_frame_equal(raw[cols], labels[cols], check_exact=True)
        raw["fail_label"] = labels.fail_label
        raw["last10_m"] = [displacement(replay / f) for f in raw.traj_file]
        groups = ["method", "scene_type"]
        if key:
            raw[key] = raw.method_params.map(lambda s, field=key: json.loads(s)[field])
            groups.insert(1, key)
            plot_param_curve(csv, key, out / f"{name}.png")
            raw.groupby(key).agg(
                n=("success", "size"),
                success=("success", "sum"),
                median_min_clearance_m=("min_clearance", "median"),
            ).to_csv(out / f"{name}_safety.csv", encoding="utf-8")
        else:
            for scene in [
                "random_test_002",
                "u_shape_test_003",
                "narrow_test_004",
                "narrow_test_008",
            ]:
                plot_trajectories(replay / "runs.csv", scene, out / f"{scene}.png")
            debug = next((replay / "traj").glob("*apf_u_shape_test_003*.debug.jsonl"))
            (out / "last_step.json").write_text(
                debug.read_text(encoding="utf-8").splitlines()[-1] + "\n",
                encoding="utf-8",
            )
        aggregate(raw, groups).to_csv(
            out / f"{name}_summary.csv", index=False, encoding="utf-8"
        )
        raw[
            ["run_id", *groups, "scene_id", "end_reason", "last10_m", "fail_label"]
        ].to_csv(out / f"{name}_labels.csv", index=False, encoding="utf-8")


if __name__ == "__main__":
    import sys

    build(Path(sys.argv[1]))
