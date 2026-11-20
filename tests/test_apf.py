"""验收测试：APF（负责人：津宁）。模块还没实现时自动跳过。

通过标准：APF 在三个单车样例场景上都能跑完，不报错，动作都在约束范围内。
（不要求到达目标——基础版 APF 在 U 形场景里陷入局部最小值是预期行为。）
"""
from __future__ import annotations

import numpy as np
import pytest

from conftest import SAMPLE_DIR, SINGLE_SAMPLES
from nav.controllers.registry import load_method_params
from nav.runner import run_episode
from nav.types import END_REASONS, V_MAX, V_MIN, W_MAX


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
