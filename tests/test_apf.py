"""验收测试：APF（负责人：津宁）。模块还没实现时自动跳过。

通过标准：APF 在三个单车样例场景上都能跑完，不报错，动作都在约束范围内。
（不要求到达目标——基础版 APF 在 U 形场景里陷入局部最小值是预期行为。）
"""
from __future__ import annotations

import numpy as np
import pytest

from conftest import SAMPLE_DIR, SINGLE_SAMPLES
from nav.controllers.apf import APFController
from nav.controllers.registry import load_method_params
from nav.geometry import ObstacleMap
from nav.runner import run_episode
from nav.types import END_REASONS, V_MAX, V_MIN, W_MAX, NeighborInfo, Observation, Pose


def make_observation(goal, obstacles=(), neighbors=(), theta=0.0):
    # 构造不依赖 IR-SIM 环境的最小观测，让公式测试保持简单、确定。
    return Observation(
        t=0.0,
        robot_id=0,
        pose=Pose(x=0.0, y=0.0, theta=theta),
        velocity=(0.0, 0.0),
        goal=goal,
        radius=0.2,
        obstacles=ObstacleMap(list(obstacles), (-20.0, -20.0, 20.0, 20.0)),
        neighbors=tuple(neighbors),
    )


@pytest.mark.parametrize("scene_id", SINGLE_SAMPLES)
def test_apf_runs_on_sample_scene(scene_id):
    params = load_method_params("apf")
    try:
        (r,) = run_episode(SAMPLE_DIR / f"{scene_id}.yaml", "apf", params)
    except NotImplementedError:
        pytest.skip("APFController 尚未实现（津宁）")

    assert r.end_reason in END_REASONS and r.end_reason != "error"
    assert r.steps >= 1
    # 控制器自己就不应该输出超限的动作（底座的裁剪只是兜底）
    assert r.n_clipped == 0
    v, w = r.traj["v_cmd"][:-1], r.traj["w_cmd"][:-1]
    assert np.isfinite(v).all() and np.isfinite(w).all()
    assert (v >= V_MIN - 1e-9).all() and (v <= V_MAX + 1e-9).all()
    assert (np.abs(w) <= W_MAX + 1e-9).all()


def test_apf_is_deterministic():
    params = load_method_params("apf")
    try:
        a = run_episode(SAMPLE_DIR / "random_demo.yaml", "apf", params, max_time=10.0)[0]
        b = run_episode(SAMPLE_DIR / "random_demo.yaml", "apf", params, max_time=10.0)[0]
    except NotImplementedError:
        pytest.skip("APFController 尚未实现（津宁）")
    np.testing.assert_array_equal(a.traj["x"], b.traj["x"])
    np.testing.assert_array_equal(a.traj["y"], b.traj["y"])


def test_apf_attractive_force_near_and_far():
    controller = APFController()

    # 距离 1 m 时使用近场公式，引力模长为 k_att*d_g=1。
    controller.act(make_observation(goal=(1.0, 0.0)))
    assert controller.debug()["F_att"] == pytest.approx(1.0)

    # 距离 4 m 时超过 d_switch=2 m，远场引力模长固定为 k_att*d_switch=2。
    controller.act(make_observation(goal=(4.0, 0.0)))
    assert controller.debug()["F_att"] == pytest.approx(2.0)


def test_apf_static_obstacle_repulsion_uses_surface_clearance():
    controller = APFController()
    circle = {"kind": "circle", "center": [1.2, 0.0], "radius": 0.5}

    action = controller.act(make_observation(goal=(0.0, 0.0), obstacles=[circle]))

    # 圆心距 1.2 m，依次扣除障碍半径 0.5 m 和本车半径 0.2 m，得到 rho=0.5 m。
    expected = 0.5 * (1.0 / 0.5 - 1.0 / 1.5) / 0.5**2
    debug = controller.debug()
    assert debug["F_att"] == pytest.approx(0.0)
    assert debug["F_rep"] == pytest.approx(expected)
    assert debug["F_norm"] == pytest.approx(expected)
    assert debug["min_clearance"] == pytest.approx(0.5)
    assert action.v == pytest.approx(0.0)
    assert action.w == pytest.approx(W_MAX)

    # 该车体表面间隙为 1.6 m，超过 d0=1.5 m，因此不再产生斥力。
    far_circle = {"kind": "circle", "center": [2.3, 0.0], "radius": 0.5}
    action = controller.act(make_observation(goal=(0.0, 0.0), obstacles=[far_circle]))
    assert action.v == pytest.approx(0.0)
    assert action.w == pytest.approx(0.0)
    assert controller.debug()["F_rep"] == pytest.approx(0.0)


def test_apf_neighbor_repulsion_subtracts_both_radii():
    controller = APFController()
    neighbor = NeighborInfo(
        robot_id=1,
        pose=Pose(x=1.0, y=0.0, theta=0.0),
        velocity=(0.0, 0.0),
        radius=0.3,
        message={},
    )

    controller.act(make_observation(goal=(0.0, 0.0), neighbors=[neighbor]))

    # 圆心距 1.0 m，扣除双方半径 0.2+0.3 m 后，同样得到 rho=0.5 m。
    expected = 0.5 * (1.0 / 0.5 - 1.0 / 1.5) / 0.5**2
    assert controller.debug()["F_rep"] == pytest.approx(expected)
    assert controller.debug()["min_clearance"] == pytest.approx(0.5)


def test_apf_zero_force_and_reverse_heading_are_safe():
    controller = APFController()

    # 目标与车心重合且没有障碍时合力为零，应直接停车。
    action = controller.act(make_observation(goal=(0.0, 0.0)))
    assert action.v == pytest.approx(0.0)
    assert action.w == pytest.approx(0.0)
    assert controller.debug()["F_norm"] == pytest.approx(0.0)

    # 目标在正后方时线速度必须为零，只允许转向，不能输出倒车速度。
    action = controller.act(make_observation(goal=(-1.0, 0.0)))
    assert action.v == pytest.approx(0.0)
    assert action.w == pytest.approx(W_MAX)
