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
