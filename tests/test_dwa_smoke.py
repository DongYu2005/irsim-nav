"""DWA 核心的冒烟测试。"""
from __future__ import annotations

import numpy as np
import pytest

from conftest import SAMPLE_DIR, SINGLE_SAMPLES
from nav.controllers.dwa import DWAController, _samples
from nav.controllers.registry import load_method_params
from nav.runner import run_episode
from nav.types import V_MAX, V_MIN, W_MAX


@pytest.fixture(scope="module")
def params():
    return load_method_params("dwa")


@pytest.mark.xfail(
    strict=False,
    reason=(
        "已知问题（2026-11-20 与东格确认后标记）：v0 的 DWA 用未调参的默认权重，在 random_demo 上"
        "正对第一个圆形障碍时减速到 0 并停住，120 s 超时。不是碰撞，也不是候选全部无效，而是"
        "(0, 0) 成了代价最小的选择。上游 PythonRobotics 靠 robot_stuck_flag_cons 强制转向绕开，"
        "那段按任务书留给改进项。调参（tune 集）或脱困改进完成后，这个测试应当通过，届时去掉 xfail。"
        "详见 docs/interface.md 附录 B。"
    ),
)
def test_dwa_reaches_goal_on_random_demo(params):
    (r,) = run_episode(SAMPLE_DIR / "random_demo.yaml", "dwa", params)
    assert r.end_reason == "success"
    assert r.sim_time < 120.0


@pytest.mark.parametrize("scene_id", SINGLE_SAMPLES)
def test_dwa_never_collides_on_samples(params, scene_id):
    """不管到没到，单车静态场景里 DWA 都不应该碰撞：它只执行整条预测轨迹都留有余量的动作。"""
    (r,) = run_episode(SAMPLE_DIR / f"{scene_id}.yaml", "dwa", params, max_time=40.0)
    assert r.end_reason != "collision"
    assert r.min_clearance >= params["safety_margin"] - 1e-6
    assert r.n_clipped == 0                                  # 自己不输出超限的动作
    v, w = r.traj["v_cmd"][:-1], r.traj["w_cmd"][:-1]
    assert (v >= V_MIN - 1e-9).all() and (v <= V_MAX + 1e-9).all()
    assert (np.abs(w) <= W_MAX + 1e-9).all()


def test_dwa_success_in_open_space(make_scene, params):
    scene = make_scene("open", [], [{"start": [3.0, 3.0, 0.0], "goal": [15.0, 12.0]}])
    (r,) = run_episode(scene, "dwa", params)
    assert r.end_reason == "success"
    assert r.path_length < 1.2 * np.hypot(12.0, 9.0)


def test_dwa_is_deterministic(params):
    a = run_episode(SAMPLE_DIR / "narrow_demo.yaml", "dwa", params, max_time=10.0)[0]
    b = run_episode(SAMPLE_DIR / "narrow_demo.yaml", "dwa", params, max_time=10.0)[0]
    for key in ("x", "y", "theta", "v_cmd", "w_cmd"):
        np.testing.assert_array_equal(a.traj[key], b.traj[key])


def test_dynamic_window_and_sampling(params):
    c = DWAController(**params)
    assert c.dynamic_window(0.0, 0.0) == pytest.approx((0.0, 0.1, -0.3, 0.3))
    assert c.dynamic_window(1.0, 1.5) == pytest.approx((0.9, 1.0, 1.2, 1.5))     # 不超过速度约束，不能倒车
    np.testing.assert_allclose(_samples(0.0, 0.1, 0.05), [0.0, 0.05, 0.1])       # 两个端点都取到
    np.testing.assert_allclose(_samples(0.0, 0.12, 0.05), [0.0, 0.05, 0.1, 0.12])
    np.testing.assert_allclose(_samples(0.3, 0.3, 0.05), [0.3])


def test_prediction_matches_irsim_kinematics(make_scene, params, test_controllers):
    """DWA 的前向预测必须和 IR-SIM 实际走出来的轨迹逐步一致。"""
    scene = make_scene("kin", [], [{"start": [5.0, 5.0, 0.3], "goal": [15.0, 15.0]}])
    (r,) = run_episode(scene, "_constant", {"v": 0.7, "w": 0.9}, max_time=2.0)
    c = DWAController(**params)
    xy, th_end = c.predict(5.0, 5.0, 0.3, np.array([0.7]), np.array([0.9]))
    np.testing.assert_allclose(xy[0, :, 0], r.traj["x"][1:21], atol=1e-9)
    np.testing.assert_allclose(xy[0, :, 1], r.traj["y"][1:21], atol=1e-9)
    assert th_end[0] == pytest.approx(r.traj["theta"][20], abs=1e-9)


def test_all_params_required():
    with pytest.raises(TypeError):
        DWAController()                                      # 参数必须显式给出，CSV 里才记得全
