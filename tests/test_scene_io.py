"""场景读写：YAML + meta.json 的生成、校验和一致性。"""
from __future__ import annotations

import json

import numpy as np
import pytest

import irsim

from conftest import MULTI_SAMPLES, SAMPLE_DIR, SINGLE_SAMPLES
from nav.geometry import ObstacleMap
from nav.scene_io import load_meta, load_scene, make_world_yaml, meta_path_for, render_preview, validate_world, write_scene

ROBOT = [{"start": [2.0, 2.0, 0.0], "goal": [18.0, 18.0]}]
OBSTACLES = [
    {"kind": "circle", "center": [5.0, 5.0], "radius": 0.8},
    {"kind": "rectangle", "center": [10.0, 10.0], "length": 2.0, "width": 1.0, "theta": 0.5},
    {"kind": "polygon", "vertices": [[14.0, 4.0], [16.0, 4.0], [15.0, 6.0]]},
    {"kind": "linestring", "vertices": [[4.0, 14.0], [7.0, 15.0]]},
]


def test_make_world_adds_boundary_and_follows_template():
    world = make_world_yaml(OBSTACLES, ROBOT)
    assert world["world"]["step_time"] == 0.1 and world["world"]["collision_mode"] == "stop"
    assert len(world["obstacle"]) == len(OBSTACLES) + 1
    assert world["obstacle"][-1]["name"] == "boundary"
    rb = world["robot"][0]
    assert rb["vel_min"] == [0, -1.5] and rb["vel_max"] == [1, 1.5] and rb["goal_threshold"] == 0.3
    assert "behavior" not in rb and "acce" not in rb
    validate_world(world)


def test_roundtrip_and_meta(tmp_path):
    world = make_world_yaml(OBSTACLES, ROBOT)
    path = write_scene(tmp_path, "rt_scene", world, scene_type="random", split="tune", seed=7, astar_length=23.456789, notes="中文备注")
    assert path.read_bytes().isascii()                       # 世界 YAML 必须是纯 ASCII
    meta = load_meta(path)
    assert list(meta) == ["scene_id", "scene_type", "split", "seed", "generator", "n_robots", "robots", "feasible", "astar_length", "notes"]
    assert meta["notes"] == "中文备注" and meta["astar_length"] == 23.457 and meta["seed"] == 7
    assert path.with_suffix(".png").is_file()

    scene = load_scene(path)
    assert scene.scene_id == "rt_scene" and scene.split == "tune" and scene.n_robots == 1
    assert scene.robots[0].start == (2.0, 2.0, 0.0) and scene.robots[0].goal == (18.0, 18.0)
    assert scene.bounds == (0.0, 0.0, 20.0, 20.0)
    assert [s["kind"] for s in scene.obstacles.shapes] == ["circle", "polygon", "polygon", "linestring", "linestring"]
    assert scene.obstacles.shapes[-1]["boundary"] is True
    assert scene.yaml_path.is_absolute()


def test_parsed_geometry_matches_irsim(tmp_path):
    """我们从 YAML 解析出的障碍，和 IR-SIM 实际加载的几何体，在随机点上的距离一致。"""
    world = make_world_yaml(OBSTACLES, ROBOT)
    path = write_scene(tmp_path, "geo", world, scene_type="random", split="sample", seed=0, preview=False)
    ours = load_scene(path).obstacles
    env = irsim.make(str(path.resolve()), headless=True, log_level="ERROR")
    try:
        theirs = ObstacleMap.from_irsim(env)
    finally:
        env.end()
    pts = np.random.default_rng(0).uniform(0.5, 19.5, size=(500, 2))
    np.testing.assert_allclose(ours.distance(pts), theirs.distance(pts), atol=1e-9)


@pytest.mark.parametrize("scene_id", SINGLE_SAMPLES + MULTI_SAMPLES)
def test_sample_scenes_load(scene_id):
    scene = load_scene(SAMPLE_DIR / f"{scene_id}.yaml")
    assert scene.split == "sample" and scene.feasible
    assert scene.n_robots == (1 if scene_id in SINGLE_SAMPLES else {"multi_door_swap": 2, "multi_circle4": 4}[scene_id])
    starts = np.array([r.start[:2] for r in scene.robots])
    goals = np.array([r.goal for r in scene.robots])
    # 起点、终点都在场地内，并且不在障碍里（车体放得下）
    assert (scene.obstacles.distance(starts) > scene.robot_radius).all()
    assert (scene.obstacles.distance(goals) > scene.robot_radius).all()
    assert (starts > 0).all() and (starts < 20).all() and (goals > 0).all() and (goals < 20).all()
    assert (SAMPLE_DIR / f"{scene_id}.png").is_file()


def test_validation_rejects_wrong_constraints():
    world = make_world_yaml([], ROBOT)
    world["robot"][0]["shape"]["radius"] = 0.3
    with pytest.raises(ValueError, match="半径"):
        validate_world(world)

    world = make_world_yaml([], ROBOT)
    world["robot"][0]["vel_min"] = [-0.5, -1.5]              # 不能倒车
    with pytest.raises(ValueError, match="vel_min"):
        validate_world(world)

    world = make_world_yaml([], ROBOT)
    world["robot"][0]["behavior"] = {"name": "dash"}
    with pytest.raises(ValueError, match="behavior"):
        validate_world(world)

    world = make_world_yaml([], ROBOT)
    world["obstacle"] = []                                   # 没有边界墙
    with pytest.raises(ValueError, match="边界墙"):
        validate_world(world)

    world = make_world_yaml([], ROBOT)
    world["obstacle"].insert(0, {"shape": {"name": "circle", "radius": 0.5}, "number": 5, "distribution": {"name": "random"}})
    with pytest.raises(ValueError):
        validate_world(world)


def test_non_ascii_yaml_rejected(tmp_path):
    world = make_world_yaml([], ROBOT)
    path = write_scene(tmp_path, "ascii_only", world, scene_type="random", split="sample", seed=0, preview=False)
    path.write_text(path.read_text(encoding="ascii") + "# 中文注释\n", encoding="utf-8")
    with pytest.raises(ValueError, match="ASCII"):
        load_scene(path)


def test_meta_mismatch_rejected(tmp_path):
    world = make_world_yaml([], ROBOT)
    path = write_scene(tmp_path, "mismatch", world, scene_type="random", split="sample", seed=0, preview=False)
    mp = meta_path_for(path)
    meta = json.loads(mp.read_text(encoding="utf-8"))
    meta["robots"][0]["goal"] = [1.0, 1.0]
    mp.write_text(json.dumps(meta), encoding="utf-8")
    with pytest.raises(ValueError, match="不一致"):
        load_scene(path)
    mp.unlink()
    with pytest.raises(FileNotFoundError):
        load_scene(path)


def test_render_preview(tmp_path):
    out = render_preview(SAMPLE_DIR / "u_shape_demo.yaml", tmp_path / "p.png")
    assert out.is_file() and out.stat().st_size > 2000
