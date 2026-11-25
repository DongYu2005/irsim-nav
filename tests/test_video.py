"""演示视频素材：从 results/sample 回放轨迹导出动画（负责人：浩文）。"""
from __future__ import annotations

import pytest

from nav.video import _label_of, load_episodes, render_clip, scene_path_for


def test_label_of():
    assert _label_of("e0003_dwa_random_demo", "random_demo") == "dwa"
    assert _label_of("e0012_dwa_pt1.0_u_shape_test_003", "u_shape_test_003") == "dwa_pt1.0"
    with pytest.raises(ValueError):
        _label_of("e0003_dwa_random_demo", "narrow_demo")


def test_load_episodes_order_and_missing(root):
    res = root / "results" / "sample"
    eps = load_episodes(res, "u_shape_demo", ["dwa", "goal_seeker"])
    assert [e.label for e in eps] == ["dwa", "goal_seeker"]
    assert eps[1].rows.iloc[0]["end_reason"] == "collision"
    assert eps[1].n_steps == int(eps[1].rows.iloc[0]["steps"])
    with pytest.raises(ValueError):
        load_episodes(res, "u_shape_demo", ["apf"])
    assert scene_path_for(res, "u_shape_demo").is_file()


def test_render_gif(root, tmp_path):
    out = render_clip(root / "results" / "sample", "narrow_demo", tmp_path / "n.gif",
                      labels=["goal_seeker"], speed=20, fps=5, hold=0.2, dpi=40)
    assert out.is_file() and out.stat().st_size > 0
