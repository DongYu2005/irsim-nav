"""超出范围的动作会被裁剪，n_clipped 计数正确。"""
from __future__ import annotations

import math

import numpy as np
import pytest

from nav.controllers.base import Controller
from nav.controllers.registry import REGISTRY
from nav.env_wrapper import NavEnv
from nav.runner import run_episode
from nav.types import V_MAX, W_MAX, Action

ROBOT = [{"start": [5.0, 5.0, 0.0], "goal": [15.0, 15.0]}]


def test_clip_action_unit():
    assert NavEnv.clip_action(0.5, 0.3) == (0.5, 0.3, False)
    assert NavEnv.clip_action(1.0, -1.5) == (1.0, -1.5, False)         # 恰好在边界上不算裁剪
    assert NavEnv.clip_action(2.0, 0.0) == (1.0, 0.0, True)
    assert NavEnv.clip_action(-0.1, 0.0) == (0.0, 0.0, True)           # 不能倒车
    assert NavEnv.clip_action(0.5, 3.0) == (0.5, 1.5, True)
    assert NavEnv.clip_action(0.5, -3.0) == (0.5, -1.5, True)
    with pytest.raises(ValueError):
        NavEnv.clip_action(math.nan, 0.0)
    with pytest.raises(ValueError):
        NavEnv.clip_action(0.0, math.inf)


def test_all_steps_clipped(make_scene, test_controllers):
    scene = make_scene("clip_all", [], ROBOT)
    (r,) = run_episode(scene, "_constant", {"v": 2.0, "w": 3.0}, max_time=2.0)
    assert r.steps == 20 and r.n_clipped == 20
    assert r.traj["clipped"][:-1].all() and r.traj["clipped"][-1] == 0
    # 记录的是裁剪后的命令；IR-SIM 实际执行的速度与之一致
    np.testing.assert_allclose(r.traj["v_cmd"][:-1], V_MAX)
    np.testing.assert_allclose(r.traj["w_cmd"][:-1], W_MAX)
    np.testing.assert_allclose(r.traj["v"][:-1], V_MAX)
    np.testing.assert_allclose(r.traj["w"][:-1], W_MAX)


def test_no_clip_within_limits(make_scene, test_controllers):
    scene = make_scene("clip_none", [], ROBOT)
    (r,) = run_episode(scene, "_constant", {"v": 1.0, "w": -1.5}, max_time=1.0)
    assert r.n_clipped == 0 and not r.traj["clipped"].any()


def test_reverse_is_clipped_to_zero(make_scene, test_controllers):
    scene = make_scene("clip_reverse", [], ROBOT)
    (r,) = run_episode(scene, "_constant", {"v": -0.5, "w": 0.0}, max_time=1.0)
    assert r.n_clipped == 10
    assert r.path_length == pytest.approx(0.0, abs=1e-12)      # 车没有后退


class _EveryThird(Controller):
    """每 3 步超限一次。"""

    name = "_every_third"

    def reset(self, scene, robot_id):
        self.k = 0

    def act(self, obs):
        self.k += 1
        return Action(5.0, 0.0) if self.k % 3 == 0 else Action(0.5, 0.0)


def test_clip_count_partial(make_scene, monkeypatch):
    monkeypatch.setitem(REGISTRY, _EveryThird.name, _EveryThird)
    scene = make_scene("clip_partial", [], ROBOT)
    (r,) = run_episode(scene, "_every_third", max_time=3.0)
    assert r.steps == 30 and r.n_clipped == 10
    assert list(np.flatnonzero(r.traj["clipped"])) == list(range(2, 30, 3))
