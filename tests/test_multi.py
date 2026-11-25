"""多车底座：邻居筛选（感知半径）、消息一步延迟、已结束的车仍是障碍。"""
from __future__ import annotations

import math

from nav.controllers.base import Controller
from nav.controllers.registry import REGISTRY
from nav.runner import run_episode
from nav.types import Action


class _Recorder(Controller):
    """原地不动，每步广播自己的步数，并把看到的邻居记下来。"""

    name = "_recorder"
    log: dict[int, list] = {}

    def reset(self, scene, robot_id):
        self.robot_id = robot_id
        self.k = 0
        _Recorder.log[robot_id] = []

    def act(self, obs):
        _Recorder.log[self.robot_id].append(
            {"t": obs.t, "ids": [n.robot_id for n in obs.neighbors], "msgs": {n.robot_id: n.message for n in obs.neighbors}}
        )
        return Action(0.0, 0.0)

    def message(self):
        self.k += 1
        return {"from": self.robot_id, "k": self.k}


THREE = [
    {"start": [5.0, 10.0, 0.0], "goal": [5.0, 15.0]},
    {"start": [8.0, 10.0, 0.0], "goal": [8.0, 15.0]},     # 离 0 号 3 m
    {"start": [15.0, 10.0, 0.0], "goal": [15.0, 15.0]},   # 离 0 号 10 m，离 1 号 7 m
]


def test_single_robot_has_no_neighbors(make_scene, monkeypatch):
    monkeypatch.setitem(REGISTRY, _Recorder.name, _Recorder)
    scene = make_scene("solo", [], THREE[:1], scene_type="random")
    run_episode(scene, "_recorder", max_time=0.3)
    assert all(e["ids"] == [] for e in _Recorder.log[0])


def test_sensing_radius_filters_neighbors(make_scene, monkeypatch):
    monkeypatch.setitem(REGISTRY, _Recorder.name, _Recorder)
    scene = make_scene("three", [], THREE)

    run_episode(scene, "_recorder", max_time=0.3, sensing_radius=None)      # 不限：看得到所有其他车
    assert [e["ids"] for e in _Recorder.log[0]] == [[1, 2]] * 3
    assert [e["ids"] for e in _Recorder.log[2]] == [[0, 1]] * 3

    run_episode(scene, "_recorder", max_time=0.3, sensing_radius=5.0)
    assert [e["ids"] for e in _Recorder.log[0]] == [[1]] * 3
    assert [e["ids"] for e in _Recorder.log[1]] == [[0]] * 3
    assert [e["ids"] for e in _Recorder.log[2]] == [[]] * 3

    run_episode(scene, "_recorder", max_time=0.3, sensing_radius=3.0)       # 恰好在半径上：算看得到
    assert _Recorder.log[0][0]["ids"] == [1]


def test_message_one_step_delay(make_scene, monkeypatch):
    monkeypatch.setitem(REGISTRY, _Recorder.name, _Recorder)
    scene = make_scene("msg", [], THREE[:2])
    run_episode(scene, "_recorder", max_time=0.4)
    seen = [e["msgs"][1] for e in _Recorder.log[0]]
    # 第 0 步还没有人广播过；第 k 步看到的是邻居在第 k−1 步广播的消息
    assert seen == [{}, {"from": 1, "k": 1}, {"from": 1, "k": 2}, {"from": 1, "k": 3}]


def test_finished_robot_stays_as_obstacle(make_scene):
    # 0 号车 0.3 s 就到达并停住；1 号车的目标在它正后方，径直撞上去
    scene = make_scene(
        "parked", [],
        [
            {"start": [9.45, 10.0, 0.0], "goal": [10.0, 10.0]},
            {"start": [4.0, 10.0, 0.0], "goal": [14.0, 10.0]},
        ],
    )
    r0, r1 = run_episode(scene, "goal_seeker")
    assert r0.end_reason == "success" and r0.steps == 3         # 走 0.3 m 后离目标 0.25 m
    assert r1.end_reason == "collision" and r1.collision_with == "robot"
    assert math.isclose(r0.traj["x"][-1], 9.75, abs_tol=1e-6)    # 到达后停在原地，没有被继续驱动
    assert r1.traj["x"][-1] < r0.traj["x"][-1]


class _StraightWatcher(Controller):
    """一直以 1 m/s 直行，并记下每步看到的邻居状态。"""

    name = "_straight_watcher"
    seen: dict[int, list] = {}

    def reset(self, scene, robot_id):
        self.robot_id = robot_id
        _StraightWatcher.seen[robot_id] = []

    def act(self, obs):
        _StraightWatcher.seen[self.robot_id].append({n.robot_id: n.status for n in obs.neighbors})
        return Action(1.0, 0.0)


def test_neighbor_status_arrived(make_scene, monkeypatch):
    monkeypatch.setitem(REGISTRY, _StraightWatcher.name, _StraightWatcher)
    # 0 号车走 3 步就到达；1 号车在另一条车道上一直看着它
    scene = make_scene(
        "status_arrived", [],
        [
            {"start": [9.45, 10.0, 0.0], "goal": [10.0, 10.0]},
            {"start": [2.0, 15.0, 0.0], "goal": [18.0, 15.0]},
        ],
    )
    r0, r1 = run_episode(scene, "_straight_watcher", max_time=0.6)
    assert r0.end_reason == "success" and r0.steps == 3
    # 邻居状态没有延迟：0 号车在第 3 步结束时到达，1 号车第 4 次观测就看到 arrived
    assert [s[0] for s in _StraightWatcher.seen[1]] == ["running"] * 3 + ["arrived"] * 3
    assert all(s[1] == "running" for s in _StraightWatcher.seen[0])


def test_neighbor_status_collided(make_scene, monkeypatch):
    monkeypatch.setitem(REGISTRY, _StraightWatcher.name, _StraightWatcher)
    # 0 号车直行撞上右边界墙（第 4 步车体越过 x = 20）；1 号车离得很远
    scene = make_scene(
        "status_collided", [],
        [
            {"start": [19.45, 5.0, 0.0], "goal": [2.0, 5.0]},
            {"start": [2.0, 15.0, 0.0], "goal": [18.0, 15.0]},
        ],
    )
    r0, r1 = run_episode(scene, "_straight_watcher", max_time=0.6)
    assert r0.end_reason == "collision" and r0.collision_with == "obstacle" and r0.steps == 4
    assert [s[0] for s in _StraightWatcher.seen[1]] == ["running"] * 4 + ["collided"] * 2


def test_min_robot_clearance(make_scene, monkeypatch):
    monkeypatch.setitem(REGISTRY, _Recorder.name, _Recorder)
    # 三辆车原地不动：0-1 相距 3 m，1-2 相距 7 m，0-2 相距 10 m；间距 = 圆心距 − 两个半径
    r0, r1, r2 = run_episode(make_scene("gaps", [], THREE), "_recorder", max_time=0.3)
    assert math.isclose(r0.min_robot_clearance, 2.6, abs_tol=1e-9)
    assert math.isclose(r1.min_robot_clearance, 2.6, abs_tol=1e-9)
    assert math.isclose(r2.min_robot_clearance, 6.6, abs_tol=1e-9)
    # 与感知半径无关：它是事后统计的真值，不是车"看到"的量
    r0b, _, _ = run_episode(make_scene("gaps_blind", [], THREE), "_recorder", max_time=0.3, sensing_radius=1.0)
    assert math.isclose(r0b.min_robot_clearance, 2.6, abs_tol=1e-9)

    (solo,) = run_episode(make_scene("gaps_solo", [], THREE[:1], scene_type="random"), "_recorder", max_time=0.3)
    assert solo.min_robot_clearance is None


def test_min_robot_clearance_on_collision(make_scene):
    scene = make_scene(
        "gaps_crash", [],
        [
            {"start": [4.0, 10.0, 0.0], "goal": [12.0, 10.0]},
            {"start": [12.0, 10.0, math.pi], "goal": [4.0, 10.0]},
        ],
    )
    ra, rb = run_episode(scene, "goal_seeker")
    assert ra.end_reason == rb.end_reason == "collision"
    assert ra.min_robot_clearance <= 0.0 and rb.min_robot_clearance <= 0.0
    assert math.isclose(ra.min_robot_clearance, rb.min_robot_clearance, abs_tol=1e-9)
