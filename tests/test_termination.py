"""终止判定（任务书 5.4）：成功、撞障碍、超时、车撞车。"""
from __future__ import annotations

import math

import numpy as np
import pytest

from nav.runner import run_episode
from nav.types import GOAL_TOLERANCE


def test_empty_scene_success(make_scene):
    scene = make_scene("empty", [], [{"start": [2.05, 10.0, 0.0], "goal": [8.0, 10.0]}])
    (r,) = run_episode(scene, "goal_seeker")
    assert r.end_reason == "success" and r.success
    assert r.collision_with == "" and r.collision_source == ""
    # 以 1 m/s 直线走 5.95 m：走了 5.7 m 后离目标 0.25 m，第一次进入 0.3 m 到达圈
    assert r.steps == 57 and r.sim_time == pytest.approx(5.7)
    assert r.path_length == pytest.approx(5.7, abs=1e-6)
    end = np.array([r.traj["x"][-1], r.traj["y"][-1]])
    assert np.linalg.norm(end - [8.0, 10.0]) < GOAL_TOLERANCE
    assert r.min_clearance > 1.0


def test_obstacle_ahead_collision(make_scene):
    scene = make_scene(
        "blocked",
        [{"kind": "circle", "center": [5.0, 10.0], "radius": 0.5}],
        [{"start": [2.0, 10.0, 0.0], "goal": [8.0, 10.0]}],
    )
    (r,) = run_episode(scene, "goal_seeker")
    assert r.end_reason == "collision" and not r.success
    assert r.collision_with == "obstacle"
    assert r.collision_source in ("irsim", "shapely", "both")
    assert r.traj["x"][-1] < 5.0            # 停在障碍前面，没有穿过去
    assert r.min_clearance <= 0.0
    assert r.steps < 40


def test_boundary_wall_collision(make_scene, test_controllers):
    # 不管目标在哪，一直往右直行：出界前撞上边界墙，算撞障碍
    scene = make_scene("wall", [], [{"start": [17.0, 10.0, 0.0], "goal": [2.0, 2.0]}])
    (r,) = run_episode(scene, "_constant", {"v": 1.0, "w": 0.0})
    assert r.end_reason == "collision" and r.collision_with == "obstacle"
    assert r.traj["x"][-1] <= 20.0 - 0.2 + 1e-6     # 车心没有越过"墙 − 半径"
    assert r.steps <= 30


def test_small_max_time_timeout(make_scene):
    scene = make_scene("far", [], [{"start": [2.0, 10.0, 0.0], "goal": [18.0, 10.0]}])
    (r,) = run_episode(scene, "goal_seeker", max_time=1.0)
    assert r.end_reason == "timeout" and not r.success
    assert r.steps == 10 and r.sim_time == pytest.approx(1.0)
    assert r.collision_with == ""
    assert len(r.traj["t"]) == 11 and len(r.decision_ms) == 10


def test_head_on_robots_collide(make_scene):
    scene = make_scene(
        "head_on", [],
        [
            {"start": [4.0, 10.0, 0.0], "goal": [12.0, 10.0]},
            {"start": [12.0, 10.0, math.pi], "goal": [4.0, 10.0]},
        ],
    )
    results = run_episode(scene, "goal_seeker")
    assert len(results) == 2
    for r in results:
        assert r.end_reason == "collision"
        assert r.collision_with == "robot"
        assert r.collision_source in ("irsim", "shapely", "both")
    gap = abs(results[0].traj["x"][-1] - results[1].traj["x"][-1])
    assert gap <= 0.4 + 1e-6                # 两个车体圆相切或重叠


def test_robots_terminate_independently(make_scene):
    # 0 号车路很短先到达；1 号车路很长，回合继续到它超时为止
    scene = make_scene(
        "independent", [],
        [
            {"start": [2.05, 5.0, 0.0], "goal": [4.0, 5.0]},
            {"start": [2.0, 15.0, 0.0], "goal": [18.0, 15.0]},
        ],
    )
    r0, r1 = run_episode(scene, "goal_seeker", max_time=5.0)
    assert r0.end_reason == "success" and r0.steps == 17
    assert r1.end_reason == "timeout" and r1.steps == 50
    assert len(r0.traj["t"]) == 18 and len(r1.traj["t"]) == 51     # 到达后不再记录
