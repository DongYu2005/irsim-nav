"""回合运行与批量实验（任务书 6.1）。

    run_episode(scene, "dwa", params)              # 跑一个回合，返回每辆车的 RobotResult
    run_batch("configs/experiments/smoke.yaml")    # 方法 × 场景 并行跑，写 CSV / 轨迹 / env.json

输出目录 results/<exp>/：
    runs.csv        每辆车每个回合一行，列顺序固定（nav.types.CSV_COLUMNS）
    env.json        实验配置 + 硬件 / 软件信息
    errors.log      出错回合的 traceback（没有出错就没有这个文件）
    traj/<run_id>_<robot_id>.npz           轨迹
    traj/<run_id>_<robot_id>.debug.jsonl   控制器 debug() 的内容（有才写）
"""
from __future__ import annotations

import csv
import glob
import json
import os
import platform
import shutil
import subprocess
import sys
import traceback
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from datetime import datetime
from pathlib import Path
from typing import Any, Sequence

import numpy as np
import yaml

from nav.controllers.registry import get_controller_class, load_method_params, make_controller
from nav.env_wrapper import NavEnv, RobotResult
from nav.scene_io import load_meta, load_scene, repo_root
from nav.types import CSV_COLUMNS, MAX_TIME, SPLITS, EpisodeRow, SceneInfo


# --------------------------------------------------------------------------- #
# 单个回合
# --------------------------------------------------------------------------- #
def run_episode(
    scene: SceneInfo | Path | str,
    method: str,
    params: dict[str, Any] | None = None,
    *,
    sensing_radius: float | None = None,
    max_time: float = MAX_TIME,
    display: bool = False,
    save_ani: bool = False,
) -> list[RobotResult]:
    """在一个场景上用一种方法跑一个回合。每辆车一个独立的控制器实例。

    出错会直接抛异常；"出错不中断整批实验"由 run_batch 负责。
    """
    scene = scene if isinstance(scene, SceneInfo) else load_scene(scene)
    controllers = [make_controller(method, params) for _ in range(scene.n_robots)]
    env = NavEnv(scene, sensing_radius=sensing_radius, max_time=max_time, display=display, save_ani=save_ani)
    try:
        for i, c in enumerate(controllers):
            c.reset(scene, i)
        while not env.done:
            env.step(controllers)
        return env.results()
    finally:
        env.close()


# --------------------------------------------------------------------------- #
# 运行环境信息
# --------------------------------------------------------------------------- #
def _cpu_name() -> str:
    name = platform.processor()
    if not name and Path("/proc/cpuinfo").is_file():
        for line in Path("/proc/cpuinfo").read_text(encoding="utf-8", errors="ignore").splitlines():
            if line.lower().startswith("model name"):
                name = line.split(":", 1)[1].strip()
                break
    return name or platform.machine()


def git_commit(root: Path) -> str:
    """当前提交的短哈希；工作区有未提交改动时加 -dirty；不在 git 仓库里时为空。"""
    try:
        kw = dict(cwd=str(root), capture_output=True, text=True, timeout=10)
        sha = subprocess.run(["git", "rev-parse", "--short", "HEAD"], **kw)
        if sha.returncode != 0:
            return ""
        dirty = subprocess.run(["git", "status", "--porcelain", "--untracked-files=no"], **kw)
        return sha.stdout.strip() + ("-dirty" if dirty.stdout.strip() else "")
    except (OSError, subprocess.SubprocessError):
        return ""


def collect_env_info(root: Path) -> dict[str, str]:
    import irsim
    import shapely

    return {
        "irsim_version": irsim.__version__,
        "python_version": platform.python_version(),
        "numpy_version": np.__version__,
        "shapely_version": shapely.__version__,
        "platform": platform.platform(),
        "cpu": _cpu_name(),
        "cpu_count": str(os.cpu_count()),
        "git_commit": git_commit(root),
    }


def _now() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


# --------------------------------------------------------------------------- #
# 实验配置
# --------------------------------------------------------------------------- #
def load_config(config: Path | str | dict, root: Path | None = None) -> tuple[dict, Path]:
    """读实验配置（任务书 5.7），补默认值并检查。返回 (配置, 仓库根目录)。"""
    if isinstance(config, dict):
        cfg = dict(config)
        root = root or repo_root()
    else:
        path = Path(config).resolve()
        with path.open("r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
        root = root or repo_root(path)
    for key in ("name", "scenes", "split", "methods"):
        if key not in cfg:
            raise ValueError(f"实验配置缺少 {key}")
    if cfg["split"] not in SPLITS:
        raise ValueError(f"split 必须是 {SPLITS} 之一，收到 {cfg['split']!r}")
    if isinstance(cfg["scenes"], str):
        cfg["scenes"] = [cfg["scenes"]]
    cfg.setdefault("sensing_radius", None)
    cfg.setdefault("max_time", MAX_TIME)
    cfg.setdefault("workers", 1)
    cfg.setdefault("save_traj", True)
    return cfg, Path(root).resolve()


def resolve_scenes(patterns: Sequence[str], split: str, root: Path) -> list[Path]:
    """展开 glob，只保留 meta.json 里 split 符合要求的场景，按 scene_id 排序（顺序固定）。"""
    found: dict[str, Path] = {}
    for pat in patterns:
        full = pat if Path(pat).is_absolute() else str(root / pat)
        matches = sorted(glob.glob(full, recursive=True))
        if not matches:
            raise FileNotFoundError(f"场景模式 {pat!r} 没有匹配到任何文件")
        for m in matches:
            p = Path(m).resolve()
            if p.suffix.lower() not in (".yaml", ".yml"):
                continue
            if load_meta(p).get("split") != split:
                continue
            if p.stem in found and found[p.stem] != p:
                raise ValueError(f"scene_id 重复：{p} 和 {found[p.stem]}")
            found[p.stem] = p
    if not found:
        raise ValueError(f"没有 split={split!r} 的场景（模式：{list(patterns)}）")
    return [found[k] for k in sorted(found)]


def resolve_methods(methods: Sequence[dict], root: Path) -> list[dict]:
    """每个方法条目解析成 {name, label, params}。

    条目格式：{name, params_file, params, label}。params_file 为空时用
    configs/methods/<name>_default.yaml（如果有）；params 是覆盖在上面的键值（参数实验用）；
    label 只用来区分同一方法的不同参数组，默认等于 name，必须互不相同。
    """
    out, labels = [], set()
    for m in methods:
        name = m["name"]
        get_controller_class(name)      # 名字写错在这里就报错，而不是跑到一半
        params = load_method_params(name, m.get("params_file"), m.get("params"), root)
        label = str(m.get("label") or name)
        if label in labels:
            raise ValueError(f"方法 label 重复：{label!r}。同一方法跑多组参数时请给每组一个不同的 label")
        labels.add(label)
        out.append({"name": name, "label": label, "params": params})
    return out


# --------------------------------------------------------------------------- #
# worker（必须是模块顶层函数：Windows 的多进程是 spawn 方式）
# --------------------------------------------------------------------------- #
def _base_row(task: dict, meta: dict, robot_id: int, env_info: dict) -> EpisodeRow:
    sr = task["sensing_radius"]
    return EpisodeRow(
        exp_name=task["exp_name"],
        run_id=task["run_id"],
        episode_id=task["episode_id"],
        method=task["method"],
        method_params=json.dumps(task["params"], sort_keys=True, ensure_ascii=False),
        scene_id=meta.get("scene_id", Path(task["scene_path"]).stem),
        scene_type=meta.get("scene_type", ""),
        split=meta.get("split", ""),
        seed=meta.get("seed", ""),
        n_robots=meta.get("n_robots", 1),
        robot_id=robot_id,
        sensing_radius=None if sr is None else float(sr),
        success=0,
        end_reason="error",
        collision_with="",
        collision_source="",
        steps=0,
        sim_time=0.0,
        path_length=0.0,
        completion_time=None,
        astar_length=meta.get("astar_length"),
        min_clearance=None,
        min_robot_clearance=None,
        decision_ms_mean=None,
        decision_ms_p95=None,
        decision_ms_max=None,
        n_clipped=0,
        traj_file="",
        irsim_version=env_info["irsim_version"],
        python_version=env_info["python_version"],
        cpu=env_info["cpu"],
        git_commit=env_info["git_commit"],
        timestamp=_now(),
    )


def _run_task(task: dict) -> dict:
    """跑一个 (方法, 场景) 回合。任何异常都在这里接住，变成 end_reason=error 的行。"""
    os.environ.setdefault("MPLBACKEND", "Agg")
    env_info = task["env_info"]
    scene_path = Path(task["scene_path"])
    try:
        meta = load_meta(scene_path)
    except Exception:  # noqa: BLE001
        meta = {}
    try:
        results = run_episode(
            scene_path, task["method"], task["params"],
            sensing_radius=task["sensing_radius"], max_time=task["max_time"],
        )
        rows = []
        traj_dir = Path(task["out_dir"]) / "traj"
        for r in results:
            row = _base_row(task, meta, r.robot_id, env_info)
            row.success = int(r.success)
            row.end_reason = r.end_reason
            row.collision_with = r.collision_with
            row.collision_source = r.collision_source
            row.steps = r.steps
            row.sim_time = r.sim_time
            row.path_length = round(r.path_length, 4)
            row.completion_time = r.sim_time if r.success else None
            row.min_clearance = round(r.min_clearance, 4)
            if r.min_robot_clearance is not None:
                row.min_robot_clearance = round(r.min_robot_clearance, 4)
            if len(r.decision_ms):
                row.decision_ms_mean = round(float(np.mean(r.decision_ms)), 4)
                row.decision_ms_p95 = round(float(np.percentile(r.decision_ms, 95)), 4)
                row.decision_ms_max = round(float(np.max(r.decision_ms)), 4)
            row.n_clipped = r.n_clipped
            if task["save_traj"]:
                traj_dir.mkdir(parents=True, exist_ok=True)
                stem = f"{task['run_id']}_{r.robot_id}"
                np.savez_compressed(traj_dir / f"{stem}.npz", **r.traj)
                row.traj_file = f"traj/{stem}.npz"
                if r.debug:
                    with (traj_dir / f"{stem}.debug.jsonl").open("w", encoding="utf-8", newline="\n") as f:
                        for d in r.debug:
                            f.write(json.dumps(d, ensure_ascii=False) + "\n")
            rows.append(asdict(row))
        return {"rows": rows, "error": None}
    except Exception:  # noqa: BLE001  一个回合报错不能让整批实验中断
        n = int(meta.get("n_robots", 1) or 1)
        rows = [asdict(_base_row(task, meta, i, env_info)) for i in range(n)]
        return {"rows": rows, "error": traceback.format_exc()}


# --------------------------------------------------------------------------- #
# 批量运行
# --------------------------------------------------------------------------- #
def write_csv(path: Path, rows: Sequence[dict]) -> None:
    with path.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(CSV_COLUMNS), lineterminator="\n")
        w.writeheader()
        for row in rows:
            w.writerow({k: ("" if row[k] is None else row[k]) for k in CSV_COLUMNS})


def run_batch(
    config: Path | str | dict,
    out_dir: Path | str | None = None,
    *,
    workers: int | None = None,
    overwrite: bool = False,
    root: Path | None = None,
    verbose: bool = True,
) -> Path:
    """按实验配置在"方法 × 场景"上批量运行，返回 runs.csv 的路径。

    - 遍历顺序固定：方法按配置里的顺序（外层），场景按 scene_id 排序（内层）。
      episode_id 就是这个顺序下的序号，CSV 的行也按这个顺序写，与并行调度无关。
    - 输出目录默认 results/<name>。已存在时默认报错；overwrite=True 时把旧目录
      **挪到** results/_archive/<name>_<时间戳>/ 再写新的——实验结果不删除。
    - workers <= 1 时在当前进程里顺序执行（调试、测试用）。
    """
    cfg, root = load_config(config, root)
    out_dir = Path(out_dir) if out_dir else root / "results" / cfg["name"]
    out_dir = out_dir if out_dir.is_absolute() else root / out_dir
    n_workers = int(cfg["workers"] if workers is None else workers)

    scenes = resolve_scenes(cfg["scenes"], cfg["split"], root)
    methods = resolve_methods(cfg["methods"], root)
    env_info = collect_env_info(root)

    if out_dir.exists() and any(out_dir.iterdir()):
        if not overwrite:
            raise FileExistsError(f"{out_dir} 已经有结果了。换一个实验名，或加 --overwrite（旧结果会被归档，不会删除）")
        archive = out_dir.parent / "_archive" / f"{out_dir.name}_{datetime.now():%Y%m%d_%H%M%S}"
        archive.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(out_dir), str(archive))
        if verbose:
            print(f"旧结果已归档到 {archive}")
    out_dir.mkdir(parents=True, exist_ok=True)

    tasks = []
    for m in methods:
        for sp in scenes:
            eid = len(tasks)
            tasks.append({
                "exp_name": cfg["name"],
                "episode_id": eid,
                "run_id": f"e{eid:04d}_{m['label']}_{sp.stem}",
                "method": m["name"],
                "params": m["params"],
                "scene_path": str(sp),
                "sensing_radius": cfg["sensing_radius"],
                "max_time": float(cfg["max_time"]),
                "save_traj": bool(cfg["save_traj"]),
                "out_dir": str(out_dir),
                "env_info": env_info,
            })

    def rel(p: Path) -> str:
        try:
            return p.relative_to(root).as_posix()
        except ValueError:
            return p.as_posix()

    env_json = {
        **env_info,
        "started_at": _now(),
        "command": " ".join(sys.argv),
        "workers": n_workers,
        "config": cfg,
        "methods_resolved": methods,
        "scenes_resolved": [rel(p) for p in scenes],
        "n_episodes": len(tasks),
    }

    if verbose:
        print(f"实验 {cfg['name']}：{len(methods)} 种方法 × {len(scenes)} 个场景 = {len(tasks)} 个回合，workers={n_workers}")

    outputs: list[dict] = []

    def _collect(task: dict, out: dict) -> None:
        outputs.append(out)
        if verbose:
            summary = ", ".join(f"r{r['robot_id']}={r['end_reason']}" for r in out["rows"])
            print(f"  [{len(outputs)}/{len(tasks)}] {task['run_id']}: {summary}", flush=True)

    if n_workers <= 1:
        for task in tasks:
            _collect(task, _run_task(task))
    else:
        with ProcessPoolExecutor(max_workers=n_workers) as pool:
            futures = [pool.submit(_run_task, t) for t in tasks]
            for task, fut in zip(tasks, futures):       # 按提交顺序取结果，输出顺序固定
                try:
                    out = fut.result()
                except Exception:  # noqa: BLE001  worker 进程本身崩了
                    try:
                        meta = load_meta(task["scene_path"])
                    except Exception:  # noqa: BLE001
                        meta = {}
                    n = int(meta.get("n_robots", 1) or 1)
                    out = {"rows": [asdict(_base_row(task, meta, i, env_info)) for i in range(n)], "error": traceback.format_exc()}
                _collect(task, out)

    rows = [r for out in outputs for r in out["rows"]]
    csv_path = out_dir / "runs.csv"
    write_csv(csv_path, rows)

    errors = [(t["run_id"], o["error"]) for t, o in zip(tasks, outputs) if o["error"]]
    if errors:
        with (out_dir / "errors.log").open("w", encoding="utf-8", newline="\n") as f:
            for run_id, tb in errors:
                f.write(f"===== {run_id} =====\n{tb}\n")

    env_json["finished_at"] = _now()
    env_json["n_rows"] = len(rows)
    env_json["n_errors"] = len(errors)
    with (out_dir / "env.json").open("w", encoding="utf-8", newline="\n") as f:
        json.dump(env_json, f, ensure_ascii=False, indent=2)
        f.write("\n")

    if verbose:
        counts: dict[str, int] = {}
        for r in rows:
            counts[r["end_reason"]] = counts.get(r["end_reason"], 0) + 1
        print(f"完成：{len(rows)} 行 -> {rel(csv_path)}；{counts}" + (f"；{len(errors)} 个回合出错，见 errors.log" if errors else ""))
    return csv_path
