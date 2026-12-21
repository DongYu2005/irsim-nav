"""汇总 APF G0-G4 的 runs.csv 与 debug.jsonl，不改写原始结果。"""
from __future__ import annotations

import csv
import json
from pathlib import Path

from nav.scene_io import repo_root

GROUPS = ("g0", "g1", "g2", "g3", "g4")
SWITCHES = {"use_escape", "use_gnron", "use_narrow"}
FIELDS = (
    "group", "episodes", "success_rate", "collision_rate", "timeout_rate", "error_rate",
    "path_length_mean", "detour_ratio_success", "completion_time_success", "min_clearance",
    "stuck_count", "escape_count", "mode_switches", "portal_count", "portal_crossings", "portal_lock_count",
)


def read_rows(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def debug_summary(result_dir: Path, row: dict[str, str]) -> dict[str, int]:
    debug_path = result_dir / row["traj_file"].replace(".npz", ".debug.jsonl")
    empty = {"stuck_count": 0, "escape_count": 0, "mode_switches": 0, "portal_count": 0, "portal_crossings": 0, "portal_lock_count": 0}
    if not debug_path.is_file():
        return empty
    with debug_path.open("r", encoding="utf-8") as f:
        records = [json.loads(line) for line in f if line.strip()]
    if not records:
        return empty
    return {key: int(records[-1].get(key, 0)) for key in empty}


def mode_transitions(result_dir: Path, row: dict[str, str], limit: int = 12) -> list[str]:
    debug_path = result_dir / row["traj_file"].replace(".npz", ".debug.jsonl")
    if not debug_path.is_file():
        return []
    with debug_path.open("r", encoding="utf-8") as f:
        records = [json.loads(line) for line in f if line.strip()]
    transitions = []
    previous = None
    for i, record in enumerate(records):
        mode = record.get("mode", "NORMAL")
        if mode != previous:
            side = record.get("escape_side") or "-"
            transitions.append(f"{i}:{mode}/{side}")
            previous = mode
    if len(transitions) <= limit:
        return transitions
    return transitions[:8] + ["..."] + transitions[-4:]


def mean(values: list[float]) -> float | None:
    return sum(values) / len(values) if values else None


def fmt(value: float | int | None, digits: int = 4) -> str:
    if value is None:
        return "—"
    return f"{value:.{digits}f}" if isinstance(value, float) else str(value)


def main() -> None:
    root = repo_root()
    result_root = root / "results"
    rows_by_group = {group: read_rows(result_root / f"apf_escape_{group}" / "runs.csv") for group in GROUPS}
    common_params = None
    for group, rows in rows_by_group.items():
        assert len(rows) == 15, f"{group} 应有 15 行，实际 {len(rows)}"
        assert all(row["split"] == "tune" for row in rows)
        assert all(int(row["n_clipped"]) == 0 for row in rows), f"{group} 出现动作裁剪"
        params = {k: v for k, v in json.loads(rows[0]["method_params"]).items() if k not in SWITCHES}
        if common_params is None:
            common_params = params
        assert params == common_params, f"{group} 的基础参数与其他组不同"

    summaries = []
    debug_by_group = {}
    for group, rows in rows_by_group.items():
        result_dir = result_root / f"apf_escape_{group}"
        debug_by_group[group] = {row["scene_id"]: debug_summary(result_dir, row) for row in rows}
        successful = [row for row in rows if row["success"] == "1"]
        detours = [float(row["path_length"]) / float(row["astar_length"]) - 1.0 for row in successful if float(row["astar_length"]) > 0.0]
        summaries.append({
            "group": group.upper(),
            "episodes": len(rows),
            "success_rate": len(successful) / len(rows),
            "collision_rate": sum(row["end_reason"] == "collision" for row in rows) / len(rows),
            "timeout_rate": sum(row["end_reason"] == "timeout" for row in rows) / len(rows),
            "error_rate": sum(row["end_reason"] == "error" for row in rows) / len(rows),
            "path_length_mean": mean([float(row["path_length"]) for row in rows]),
            "detour_ratio_success": mean(detours),
            "completion_time_success": mean([float(row["completion_time"]) for row in successful]),
            "min_clearance": min(float(row["min_clearance"]) for row in rows),
            "stuck_count": sum(debug_by_group[group][row["scene_id"]]["stuck_count"] for row in rows),
            "escape_count": sum(debug_by_group[group][row["scene_id"]]["escape_count"] for row in rows),
            "mode_switches": sum(debug_by_group[group][row["scene_id"]]["mode_switches"] for row in rows),
            "portal_count": sum(debug_by_group[group][row["scene_id"]]["portal_count"] for row in rows),
            "portal_crossings": sum(debug_by_group[group][row["scene_id"]]["portal_crossings"] for row in rows),
            "portal_lock_count": sum(debug_by_group[group][row["scene_id"]]["portal_lock_count"] for row in rows),
        })

    comparison_csv = result_root / "apf_escape_comparison.csv"
    with comparison_csv.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(summaries)

    headers = ["组别", "成功率", "碰撞率", "超时率", "平均路径", "成功绕远比", "成功用时", "最小净空", "停滞", "逃逸", "切换", "门洞", "穿越", "锁定"]
    lines = ["# APF G0–G4 消融对照", "", "仅使用 15 个 split=tune 场景；绕远比和完成时间只统计成功回合。", "", "| " + " | ".join(headers) + " |", "|" + "---|" * len(headers)]
    for row in summaries:
        values = [
            row["group"], f"{row['success_rate']:.1%}", f"{row['collision_rate']:.1%}", f"{row['timeout_rate']:.1%}",
            fmt(row["path_length_mean"]), fmt(row["detour_ratio_success"]), fmt(row["completion_time_success"]),
            fmt(row["min_clearance"]), row["stuck_count"], row["escape_count"], row["mode_switches"],
            row["portal_count"], row["portal_crossings"], row["portal_lock_count"],
        ]
        lines.append("| " + " | ".join(map(str, values)) + " |")
    lines.extend(["", "## 分场景类型成功数", "", "| 组别 | random | u_shape | narrow |", "|---|---:|---:|---:|"])
    for group, rows in rows_by_group.items():
        counts = []
        for scene_type in ("random", "u_shape", "narrow"):
            subset = [row for row in rows if row["scene_type"] == scene_type]
            counts.append(f"{sum(row['success'] == '1' for row in subset)}/{len(subset)}")
        lines.append(f"| {group.upper()} | " + " | ".join(counts) + " |")
    (result_root / "apf_escape_comparison.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    by_scene = {group: {row["scene_id"]: row for row in rows} for group, rows in rows_by_group.items()}
    cases = []
    for scene_id in sorted(by_scene["g0"]):
        if by_scene["g0"][scene_id]["success"] == "0" and any(by_scene[group][scene_id]["success"] == "1" for group in ("g2", "g3", "g4")):
            cases.append(scene_id)
    case_lines = ["# APF 改进成功案例", "", "轨迹与 debug 文件保留在本地 results/，不提交 Git。", ""]
    if not cases:
        case_lines.append("本轮没有 G0 失败而 G2/G3/G4 成功的场景；如实保留该负结果。")
    for scene_id in cases:
        row0 = by_scene["g0"][scene_id]
        case_lines.extend([f"## {scene_id}", "", f"类型：{row0['scene_type']}；G0：{row0['end_reason']}。", "", "| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |", "|---|---|---:|---:|---:|---|---|"])
        for group in ("g0", "g2", "g3", "g4"):
            row = by_scene[group][scene_id]
            debug_path = row["traj_file"].replace(".npz", ".debug.jsonl")
            case_lines.append(
                f"| {group.upper()} | {row['end_reason']} | {row['path_length']} | {row['completion_time'] or '—'} | {row['min_clearance']} | "
                f"[npz](apf_escape_{group}/{row['traj_file']}) | [jsonl](apf_escape_{group}/{debug_path}) |"
            )
        transitions = mode_transitions(result_root / "apf_escape_g2", by_scene["g2"][scene_id])
        counts = debug_by_group["g2"][scene_id]
        case_lines.append(f"G2 debug：停滞 {counts['stuck_count']} 次，逃逸 {counts['escape_count']} 次，模式切换 {counts['mode_switches']} 次。")
        case_lines.append("G2 模式序列（步:模式/侧）：`" + " → ".join(transitions) + "`")
        for group in ("g3", "g4"):
            portal = debug_by_group[group][scene_id]
            case_lines.append(
                f"{group.upper()} 门洞：检测 {portal['portal_count']} 次，穿越 {portal['portal_crossings']} 次，"
                f"锁定 {portal['portal_lock_count']} 次。"
            )
        case_lines.append("")
    (result_root / "apf_escape_cases.md").write_text("\n".join(case_lines), encoding="utf-8")
    print(f"写入 {comparison_csv}")
    print(f"改进成功案例：{cases or '无'}")


if __name__ == "__main__":
    main()
