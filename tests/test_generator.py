"""验收测试：场景生成器和可行性检查（负责人：浩文）。模块还没实现时自动跳过。

通过标准：对每个类型生成 3 个场景，feasible=True；起点和终点不在障碍里、都在场地内；
给定相同种子时生成结果完全一致。
"""
from __future__ import annotations

import numpy as np
import pytest

from nav.scene_io import load_meta, load_scene, meta_path_for
from nav.scenes import feasibility, generator

SCENE_TYPES = ("random", "u_shape", "narrow")
SEEDS = (0, 1, 2)
MARGIN = 0.05


def _generate(scene_type, seed, out_dir):
    try:
        return generator.generate(scene_type, seed, "tune", out_dir)
    except NotImplementedError:
        pytest.skip("nav.scenes.generator.generate 尚未实现（浩文）")


@pytest.mark.parametrize("scene_type", SCENE_TYPES)
def test_generated_scenes_are_valid(scene_type, tmp_path):
    for seed in SEEDS:
        path = _generate(scene_type, seed, tmp_path)
        assert path.is_file() and meta_path_for(path).is_file()
        scene = load_scene(path)                 # 同时校验了 YAML 与 meta 一致、符合题目约束
        meta = load_meta(path)
        assert scene.scene_type == scene_type and scene.split == "tune" and scene.seed == seed
        assert scene.n_robots == 1
        assert meta["feasible"] is True
        assert meta["astar_length"] is not None and np.isfinite(meta["astar_length"])

        start = np.array([scene.robots[0].start[:2]])
        goal = np.array([scene.robots[0].goal])
        xmin, ymin, xmax, ymax = scene.bounds
        for p in (start, goal):
            assert xmin < p[0, 0] < xmax and ymin < p[0, 1] < ymax          # 在场地内
            # 不在障碍里：车体（半径 + 余量）放得下。边界墙也是障碍，所以同时保证了离墙的距离
            assert scene.obstacles.distance(p)[0] > scene.robot_radius + MARGIN
        # A* 长度不可能比直线距离短
        assert meta["astar_length"] >= float(np.linalg.norm(goal - start)) - 0.3


@pytest.mark.parametrize("scene_type", SCENE_TYPES)
def test_same_seed_same_scene(scene_type, tmp_path):
    a = _generate(scene_type, 3, tmp_path / "a")
    b = _generate(scene_type, 3, tmp_path / "b")
    c = _generate(scene_type, 4, tmp_path / "c")
    assert a.name == b.name
    assert a.read_bytes() == b.read_bytes()                                  # 逐字节相同
    assert meta_path_for(a).read_bytes() == meta_path_for(b).read_bytes()
    assert a.read_bytes() != c.read_bytes()                                  # 不同种子确实不同


def test_feasibility_agrees_with_meta(tmp_path):
    path = _generate("random", 0, tmp_path)
    try:
        ok, length = feasibility.check(path)
    except NotImplementedError:
        pytest.skip("nav.scenes.feasibility.check 尚未实现（浩文）")
    meta = load_meta(path)
    assert ok is True
    assert length == pytest.approx(meta["astar_length"], abs=1e-2)


def test_feasibility_detects_blocked_scene(make_scene):
    # 一堵没有门的墙把起点和终点完全隔开
    scene = make_scene(
        "blocked_wall",
        [{"kind": "rectangle", "center": [10.0, 10.0], "length": 0.4, "width": 20.0}],
        [{"start": [3.0, 10.0, 0.0], "goal": [17.0, 10.0]}],
    )
    try:
        ok, length = feasibility.check(scene.yaml_path)
    except NotImplementedError:
        pytest.skip("nav.scenes.feasibility.check 尚未实现（浩文）")
    assert ok is False and length == float("inf")
