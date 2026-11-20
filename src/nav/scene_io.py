"""场景读写：世界 YAML（IR-SIM 可直接加载）+ meta.json（任务书 5.1、6.4）。

每个场景由两个文件组成：<scene_id>.yaml 和 <scene_id>.meta.json，可选 <scene_id>.png 预览图。

    world = make_world_yaml(obstacles, robots)          # 生成世界 dict，自动加边界墙
    path = write_scene(out_dir, "my_scene", world, scene_type="random", split="tune", seed=1)
    scene = load_scene(path)                            # -> SceneInfo
"""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np
import yaml

from nav.geometry import ObstacleMap, boundary_shape, rectangle_vertices
from nav.types import (
    DT,
    GOAL_TOLERANCE,
    ROBOT_RADIUS,
    SCENE_TYPES,
    SPLITS,
    V_MAX,
    V_MIN,
    W_MAX,
    RobotSpec,
    SceneInfo,
)

_TOL = 1e-6


# --------------------------------------------------------------------------- #
# 路径
# --------------------------------------------------------------------------- #
def repo_root(start: Path | None = None) -> Path:
    """仓库根目录：从 start（默认是本文件）向上找第一个含 pyproject.toml 的目录。"""
    here = (start or Path(__file__)).resolve()
    for p in [here, *here.parents]:
        if (p / "pyproject.toml").is_file():
            return p
    return Path.cwd().resolve()


def meta_path_for(yaml_path: Path | str) -> Path:
    yaml_path = Path(yaml_path)
    return yaml_path.with_name(yaml_path.stem + ".meta.json")


def _round(x: float) -> float:
    """写文件前把浮点数收拾干净（去掉 1e-17 这类尾巴，整数值仍输出为 float）。"""
    return round(float(x), 6) + 0.0


# --------------------------------------------------------------------------- #
# 生成世界 YAML
# --------------------------------------------------------------------------- #
def load_world_template(template_path: Path | str | None = None) -> dict:
    path = Path(template_path) if template_path else repo_root() / "configs" / "world_template.yaml"
    with path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _as_robot_spec(r: Any) -> RobotSpec:
    if isinstance(r, RobotSpec):
        return r
    start, goal = r["start"], r["goal"]
    if len(start) != 3 or len(goal) < 2:
        raise ValueError(f"robot 需要 start=[x, y, theta] 和 goal=[x, y]，收到 {r}")
    return RobotSpec(start=(float(start[0]), float(start[1]), float(start[2])), goal=(float(goal[0]), float(goal[1])))


def _shape_to_irsim(shape: dict) -> dict:
    kind = shape["kind"]
    if kind == "circle":
        return {
            "shape": {"name": "circle", "radius": _round(shape["radius"])},
            "state": [_round(shape["center"][0]), _round(shape["center"][1]), 0.0],
        }
    if kind == "rectangle":
        return {
            "shape": {"name": "rectangle", "length": _round(shape["length"]), "width": _round(shape["width"])},
            "state": [_round(shape["center"][0]), _round(shape["center"][1]), _round(shape.get("theta", 0.0))],
        }
    if kind in ("polygon", "linestring"):
        # 顶点直接写世界坐标，所以 state 必须显式写成 [0, 0, 0]
        # （IR-SIM 不写 state 时默认值不是原点，顶点会被平移，见 docs/interface.md 附录）
        return {
            "shape": {"name": kind, "vertices": [[_round(p[0]), _round(p[1])] for p in shape["vertices"]]},
            "state": [0.0, 0.0, 0.0],
        }
    raise ValueError(f"不支持的障碍类型 kind={kind!r}")


def make_world_yaml(
    obstacles: Sequence[dict],
    robots: Sequence[RobotSpec | dict],
    template_path: Path | str | None = None,
) -> dict:
    """生成 IR-SIM 能加载的世界 dict。

    参数
    ----
    obstacles : 形状描述列表，格式见 nav.geometry 的模块说明
        （circle / rectangle / polygon / linestring）。**不要**自己加边界墙，这里会自动加。
    robots : RobotSpec 或 {"start": [x, y, theta], "goal": [x, y]} 的列表，顺序即 robot_id。

    返回的 dict 用 write_scene() 写盘，或自己 yaml.safe_dump。
    """
    tpl = load_world_template(template_path)
    world = {"world": copy.deepcopy(tpl["world"])}
    proto = tpl["robot"][0]
    specs = [_as_robot_spec(r) for r in robots]
    if not specs:
        raise ValueError("至少要有一辆车")

    world["robot"] = []
    for spec in specs:
        entry = copy.deepcopy(proto)
        entry["state"] = [_round(v) for v in spec.start]
        entry["goal"] = [_round(spec.goal[0]), _round(spec.goal[1]), 0.0]
        world["robot"].append(entry)

    world["obstacle"] = [_shape_to_irsim(s) for s in obstacles if not s.get("boundary")]
    wall = _shape_to_irsim(boundary_shape(_world_bounds(world)))
    world["obstacle"].append({"name": "boundary", **wall})

    validate_world(world)
    return world


# --------------------------------------------------------------------------- #
# 解析与校验世界 YAML
# --------------------------------------------------------------------------- #
def _world_bounds(world: dict) -> tuple[float, float, float, float]:
    w = world["world"]
    ox, oy = (float(v) for v in w.get("offset", [0, 0])[:2])
    return (ox, oy, ox + float(w["width"]), oy + float(w["height"]))


def _is_boundary(verts: Sequence[Sequence[float]], bounds: Sequence[float]) -> bool:
    """一条折线是不是场地边界墙：所有顶点都在边界矩形上，并且四个角都出现过。"""
    xmin, ymin, xmax, ymax = bounds
    corners = {(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)}
    seen = set()
    for x, y in verts:
        on_edge = (abs(x - xmin) < _TOL or abs(x - xmax) < _TOL) and ymin - _TOL <= y <= ymax + _TOL
        on_edge = on_edge or ((abs(y - ymin) < _TOL or abs(y - ymax) < _TOL) and xmin - _TOL <= x <= xmax + _TOL)
        if not on_edge:
            return False
        for c in corners:
            if abs(x - c[0]) < _TOL and abs(y - c[1]) < _TOL:
                seen.add(c)
    return len(seen) == 4


def _transform(verts: Sequence[Sequence[float]], state: Sequence[float]) -> list[list[float]]:
    """IR-SIM 的做法：局部顶点先绕原点转 theta，再平移 (x, y)。"""
    x, y, th = float(state[0]), float(state[1]), float(state[2]) if len(state) > 2 else 0.0
    c, s = math.cos(th), math.sin(th)
    return [[x + c * px - s * py, y + s * px + c * py] for px, py in verts]


_ALLOWED_OBSTACLE_KEYS = {"shape", "state", "name", "color", "plot", "static", "kinematics", "description", "unobstructed"}


def shapes_from_world(world: dict) -> tuple[list[dict], tuple[float, float, float, float]]:
    """把世界 dict 的 obstacle 段解析成形状描述列表（世界坐标）。返回 (shapes, bounds)。

    只支持"每个条目是一个写明 state 的静态障碍"这种写法；IR-SIM 的 number / distribution /
    behavior 等批量或动态写法会报错，免得我们算的几何和仿真里的不一致。
    """
    bounds = _world_bounds(world)
    shapes: list[dict] = []
    for i, ob in enumerate(world.get("obstacle") or []):
        where = f"obstacle[{i}]"
        extra = set(ob) - _ALLOWED_OBSTACLE_KEYS
        if extra:
            raise ValueError(f"{where}: 不支持的键 {sorted(extra)}（场景里只能有逐个写明的静态障碍）")
        if "state" not in ob:
            raise ValueError(f"{where}: 必须显式写 state（IR-SIM 的默认 state 不是原点）")
        if ob.get("kinematics") not in (None, {}, {"name": "static"}) or ob.get("unobstructed"):
            raise ValueError(f"{where}: 障碍必须是静态、参与碰撞的")
        sh, state = ob["shape"], ob["state"]
        name = sh.get("name")
        if name == "circle":
            shapes.append({"kind": "circle", "center": [float(state[0]), float(state[1])], "radius": float(sh["radius"])})
        elif name == "rectangle":
            verts = rectangle_vertices(state[:2], float(sh.get("length", 1.0)), float(sh.get("width", 1.0)), float(state[2]) if len(state) > 2 else 0.0)
            shapes.append({"kind": "polygon", "vertices": verts})
        elif name in ("polygon", "linestring"):
            if "vertices" not in sh or sh.get("random_shape"):
                raise ValueError(f"{where}: {name} 必须给出 vertices，不支持 random_shape")
            verts = _transform(sh["vertices"], state)
            shape = {"kind": name, "vertices": verts}
            if name == "linestring" and _is_boundary(verts, bounds):
                shape["boundary"] = True
            shapes.append(shape)
        else:
            raise ValueError(f"{where}: 不支持的形状 {name!r}，只支持 circle / rectangle / polygon / linestring")
    return shapes, bounds


def robots_from_world(world: dict) -> list[RobotSpec]:
    out = []
    for i, rb in enumerate(world.get("robot") or []):
        if "state" not in rb or "goal" not in rb:
            raise ValueError(f"robot[{i}]: 必须显式写 state 和 goal")
        st, g = rb["state"], rb["goal"]
        if not isinstance(g[0], (int, float)):
            raise ValueError(f"robot[{i}]: 只支持单个目标点 goal=[x, y, theta]")
        out.append(RobotSpec(start=(float(st[0]), float(st[1]), float(st[2])), goal=(float(g[0]), float(g[1]))))
    return out


def validate_world(world: dict) -> None:
    """检查世界 dict 是否符合题目约束（与 world_template.yaml 一致）。不符合时抛 ValueError。"""
    errs: list[str] = []
    w = world.get("world", {})
    for key, want in (("step_time", DT), ("sample_time", DT)):
        if abs(float(w.get(key, -1)) - want) > _TOL:
            errs.append(f"world.{key} 应为 {want}，实际 {w.get(key)}")
    if w.get("collision_mode") != "stop":
        errs.append(f"world.collision_mode 应为 'stop'，实际 {w.get('collision_mode')!r}")
    if w.get("control_mode", "auto") != "auto":
        errs.append(f"world.control_mode 应为 'auto'，实际 {w.get('control_mode')!r}")

    robots = world.get("robot") or []
    if not robots:
        errs.append("至少要有一辆车")
    for i, rb in enumerate(robots):
        p = f"robot[{i}]"
        if (rb.get("kinematics") or {}).get("name") != "diff":
            errs.append(f"{p}.kinematics.name 应为 'diff'")
        if (rb.get("kinematics") or {}).get("noise"):
            errs.append(f"{p}.kinematics.noise 必须关闭")
        sh = rb.get("shape") or {}
        if sh.get("name") != "circle" or abs(float(sh.get("radius", -1)) - ROBOT_RADIUS) > _TOL:
            errs.append(f"{p}.shape 应为半径 {ROBOT_RADIUS} 的圆，实际 {sh}")
        if [float(v) for v in rb.get("vel_min", [])] != [V_MIN, -W_MAX]:
            errs.append(f"{p}.vel_min 应为 [{V_MIN}, {-W_MAX}]，实际 {rb.get('vel_min')}")
        if [float(v) for v in rb.get("vel_max", [])] != [V_MAX, W_MAX]:
            errs.append(f"{p}.vel_max 应为 [{V_MAX}, {W_MAX}]，实际 {rb.get('vel_max')}")
        if abs(float(rb.get("goal_threshold", -1)) - GOAL_TOLERANCE) > _TOL:
            errs.append(f"{p}.goal_threshold 应为 {GOAL_TOLERANCE}，实际 {rb.get('goal_threshold')}")
        if rb.get("arrive_mode", "position") != "position":
            errs.append(f"{p}.arrive_mode 应为 'position'")
        for banned in ("behavior", "acce", "number", "distribution", "sensors"):
            if banned in rb:
                errs.append(f"{p} 不允许设置 {banned}")
    try:
        shapes, _ = shapes_from_world(world)
        robots_from_world(world)
        if not any(s.get("boundary") for s in shapes):
            errs.append("缺少四面边界墙（用 make_world_yaml 生成会自动加）")
    except (ValueError, KeyError, TypeError, IndexError) as e:
        errs.append(str(e))
    if errs:
        raise ValueError("世界文件不符合约定：\n  - " + "\n  - ".join(errs))


# --------------------------------------------------------------------------- #
# 读写场景
# --------------------------------------------------------------------------- #
def write_scene(
    out_dir: Path | str,
    scene_id: str,
    world: dict,
    *,
    scene_type: str,
    split: str,
    seed: int,
    generator: str = "handwritten",
    feasible: bool = True,
    astar_length: float | None = None,
    notes: str = "",
    preview: bool = True,
) -> Path:
    """写出 <scene_id>.yaml、<scene_id>.meta.json（以及可选的 <scene_id>.png）。返回 YAML 路径。"""
    if scene_type not in SCENE_TYPES:
        raise ValueError(f"scene_type 必须是 {SCENE_TYPES} 之一，收到 {scene_type!r}")
    if split not in SPLITS:
        raise ValueError(f"split 必须是 {SPLITS} 之一，收到 {split!r}")
    validate_world(world)
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    yaml_path = out_dir / f"{scene_id}.yaml"
    if not scene_id.isascii():
        raise ValueError(f"scene_id 只能用 ASCII 字符：{scene_id!r}")
    # 世界 YAML 必须是纯 ASCII：IR-SIM 用系统默认编码读文件，中文 Windows 上是 GBK，
    # 文件里有中文就会 UnicodeDecodeError。中文说明请写在 meta.json 的 notes 里。
    with yaml_path.open("w", encoding="ascii", newline="\n") as f:
        f.write(f"# {scene_id}: generated by nav.scene_io.write_scene, paired with {scene_id}.meta.json.\n")
        f.write("# ASCII only (IR-SIM reads this file with the system default encoding). Do not edit by hand.\n")
        yaml.safe_dump(world, f, sort_keys=False, default_flow_style=None, allow_unicode=False, width=120)

    robots = robots_from_world(world)
    meta = {
        "scene_id": scene_id,
        "scene_type": scene_type,
        "split": split,
        "seed": int(seed),
        "generator": generator,
        "n_robots": len(robots),
        "robots": [{"start": list(r.start), "goal": list(r.goal)} for r in robots],
        "feasible": bool(feasible),
        "astar_length": None if astar_length is None else round(float(astar_length), 3),
        "notes": notes,
    }
    with meta_path_for(yaml_path).open("w", encoding="utf-8", newline="\n") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
        f.write("\n")
    if preview:
        render_preview(yaml_path, yaml_path.with_suffix(".png"))
    return yaml_path


def load_world(yaml_path: Path | str) -> dict:
    """读世界 YAML。文件必须是纯 ASCII（原因见 write_scene 里的注释）。"""
    raw = Path(yaml_path).read_bytes()
    if not raw.isascii():
        raise ValueError(
            f"{Path(yaml_path).name}: 世界 YAML 里有非 ASCII 字符（比如中文注释）。"
            "IR-SIM 在中文 Windows 上按 GBK 读文件会报错，请把中文说明移到 meta.json 的 notes 里"
        )
    return yaml.safe_load(raw.decode("ascii"))


def load_meta(yaml_path: Path | str) -> dict:
    """读场景的 meta.json（传入的是世界 YAML 的路径）。"""
    mp = meta_path_for(yaml_path)
    if not mp.is_file():
        raise FileNotFoundError(f"找不到 {mp.name}：每个场景都要有配套的 meta.json")
    with mp.open("r", encoding="utf-8") as f:
        return json.load(f)


def load_scene(yaml_path: Path | str) -> SceneInfo:
    """读一个场景，校验 YAML 与 meta.json 是否一致，返回 SceneInfo。"""
    yaml_path = Path(yaml_path).resolve()
    world = load_world(yaml_path)
    try:
        validate_world(world)
    except ValueError as e:
        raise ValueError(f"{yaml_path.name}: {e}") from None
    meta = load_meta(yaml_path)
    shapes, bounds = shapes_from_world(world)
    robots = robots_from_world(world)

    errs = []
    if meta.get("scene_id") != yaml_path.stem:
        errs.append(f"scene_id={meta.get('scene_id')!r} 与文件名 {yaml_path.stem!r} 不一致")
    if meta.get("scene_type") not in SCENE_TYPES:
        errs.append(f"scene_type={meta.get('scene_type')!r} 不在 {SCENE_TYPES} 里")
    if meta.get("split") not in SPLITS:
        errs.append(f"split={meta.get('split')!r} 不在 {SPLITS} 里")
    meta_robots = meta.get("robots") or []
    if meta.get("n_robots") != len(robots) or len(meta_robots) != len(robots):
        errs.append(f"n_robots={meta.get('n_robots')}、robots 条数 {len(meta_robots)} 与 YAML 里的 {len(robots)} 辆车不一致")
    else:
        for i, (mr, r) in enumerate(zip(meta_robots, robots)):
            if not np.allclose(mr["start"], r.start, atol=1e-6) or not np.allclose(mr["goal"], r.goal, atol=1e-6):
                errs.append(f"robots[{i}] 的 start/goal 与 YAML 不一致：meta={mr}，YAML={r}")
    if errs:
        raise ValueError(f"{meta_path_for(yaml_path).name} 有问题：\n  - " + "\n  - ".join(errs))

    astar = meta.get("astar_length")
    return SceneInfo(
        scene_id=meta["scene_id"],
        scene_type=meta["scene_type"],
        split=meta["split"],
        seed=int(meta.get("seed", 0)),
        generator=str(meta.get("generator", "")),
        n_robots=len(robots),
        robots=tuple(robots),
        feasible=bool(meta.get("feasible", True)),
        astar_length=None if astar is None else float(astar),
        notes=str(meta.get("notes", "")),
        yaml_path=yaml_path,
        bounds=bounds,
        obstacles=ObstacleMap(shapes, bounds),
    )


# --------------------------------------------------------------------------- #
# 预览图
# --------------------------------------------------------------------------- #
ROBOT_COLORS = ("#1f77b4", "#d62728", "#2ca02c", "#9467bd", "#ff7f0e", "#17becf", "#8c564b", "#e377c2")


def draw_scene(ax: Any, scene: SceneInfo) -> None:
    """在 matplotlib 的 ax 上画出障碍、起点（带朝向）和目标（带 0.3 m 到达圈）。分析作图可复用。"""
    from matplotlib.patches import Circle, Polygon as MplPolygon

    xmin, ymin, xmax, ymax = scene.bounds
    for s in scene.obstacles.shapes:
        if s["kind"] == "circle":
            ax.add_patch(Circle(s["center"], s["radius"], facecolor="#555555", edgecolor="black", linewidth=0.8))
        elif s["kind"] == "polygon":
            ax.add_patch(MplPolygon(s["vertices"], closed=True, facecolor="#555555", edgecolor="black", linewidth=0.8))
        else:
            v = np.asarray(s["vertices"])
            ax.plot(v[:, 0], v[:, 1], color="black", linewidth=2.0 if s.get("boundary") else 1.5)
    for i, r in enumerate(scene.robots):
        c = ROBOT_COLORS[i % len(ROBOT_COLORS)]
        x, y, th = r.start
        ax.add_patch(Circle((x, y), scene.robot_radius, facecolor=c, edgecolor="black", linewidth=0.6, zorder=3))
        ax.plot([x, x + 0.6 * math.cos(th)], [y, y + 0.6 * math.sin(th)], color=c, linewidth=1.5, zorder=3)
        ax.plot(*r.goal, marker="*", markersize=11, color=c, markeredgecolor="black", markeredgewidth=0.5, zorder=3)
        ax.add_patch(Circle(r.goal, GOAL_TOLERANCE, fill=False, linestyle="--", edgecolor=c, linewidth=0.8, zorder=3))
        if scene.n_robots > 1:
            ax.annotate(str(i), (x, y), textcoords="offset points", xytext=(6, 6), fontsize=8, color=c)
    ax.set_xlim(xmin - 0.5, xmax + 0.5)
    ax.set_ylim(ymin - 0.5, ymax + 0.5)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")


def render_preview(scene_path: Path | str, out_png: Path | str) -> Path:
    """生成场景预览图。不走 pyplot，不会弹窗，也不影响 IR-SIM 的后端设置。"""
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    scene = load_scene(scene_path)
    fig = Figure(figsize=(5, 5), dpi=110)
    FigureCanvasAgg(fig)
    ax = fig.add_subplot(111)
    draw_scene(ax, scene)
    title = f"{scene.scene_id}  [{scene.scene_type}/{scene.split}]"
    if scene.astar_length is not None:
        title += f"  A*={scene.astar_length:.1f} m"
    ax.set_title(title, fontsize=9)
    fig.tight_layout()
    out_png = Path(out_png)
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    return out_png
