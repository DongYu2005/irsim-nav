"""APF 改进版的公式、状态机、消融开关与回合级验收。"""
from __future__ import annotations

import numpy as np
import pytest

from conftest import SAMPLE_DIR, SINGLE_SAMPLES
from nav.controllers.apf import APFController
from nav.controllers.apf_escape import APFEscapeController
from nav.controllers.registry import get_controller_class, load_method_params
from nav.geometry import ObstacleMap
from nav.runner import run_episode
from nav.types import V_MAX, V_MIN, W_MAX, Observation, Pose


def make_observation(goal=(4.0, 0.0), obstacles=(), position=(0.0, 0.0), theta=0.0, velocity=(0.0, 0.0), t=0.0):
    return Observation(
        t=t,
        robot_id=0,
        pose=Pose(x=position[0], y=position[1], theta=theta),
        velocity=velocity,
        goal=goal,
        radius=0.2,
        obstacles=ObstacleMap(list(obstacles), (-20.0, -20.0, 20.0, 20.0)),
        neighbors=(),
    )


def escape_params(**overrides):
    params = load_method_params("apf_escape")
    params.update(overrides)
    return params


def test_apf_escape_registered_and_default_is_opt_in():
    assert get_controller_class("apf_escape") is APFEscapeController
    params = load_method_params("apf_escape")
    assert params["use_escape"] is False
    assert params["use_gnron"] is False
    assert params["use_narrow"] is False
    tuned = load_method_params("apf", "configs/methods/apf_tuned.yaml")
    for key, value in tuned.items():
        assert params[key] == value


def test_all_switches_off_match_base_apf_trajectory():
    base = run_episode(SAMPLE_DIR / "u_shape_demo.yaml", "apf", load_method_params("apf", "configs/methods/apf_tuned.yaml"), max_time=8.0)[0]
    improved = run_episode(SAMPLE_DIR / "u_shape_demo.yaml", "apf_escape", load_method_params("apf_escape"), max_time=8.0)[0]
    for field in ("x", "y", "theta", "v_cmd", "w_cmd", "v", "w"):
        np.testing.assert_array_equal(improved.traj[field], base.traj[field])
    assert improved.n_clipped == 0


def test_escape_episode_is_deterministic_after_reset():
    params = escape_params(use_escape=True)
    first = run_episode(SAMPLE_DIR / "u_shape_demo.yaml", "apf_escape", params, max_time=8.0)[0]
    second = run_episode(SAMPLE_DIR / "u_shape_demo.yaml", "apf_escape", params, max_time=8.0)[0]
    for field in ("x", "y", "theta", "v_cmd", "w_cmd"):
        np.testing.assert_array_equal(first.traj[field], second.traj[field])
    assert first.debug == second.debug


def test_escape_reaches_goal_on_tune_u_shape_case():
    scene = SAMPLE_DIR.parent / "tune" / "u_shape_tune_1000.yaml"
    result = run_episode(scene, "apf_escape", escape_params(use_escape=True))[0]
    assert result.end_reason == "success"
    assert result.n_clipped == 0


@pytest.mark.parametrize("scene_id", SINGLE_SAMPLES)
def test_full_improvement_actions_are_finite_and_not_clipped(scene_id):
    params = escape_params(use_escape=True, use_gnron=True, use_narrow=True)
    result = run_episode(SAMPLE_DIR / f"{scene_id}.yaml", "apf_escape", params, max_time=5.0)[0]
    assert result.end_reason != "error"
    assert result.n_clipped == 0
    v, w = result.traj["v_cmd"][:-1], result.traj["w_cmd"][:-1]
    assert np.isfinite(v).all() and np.isfinite(w).all()
    assert (v >= V_MIN).all() and (v <= V_MAX).all()
    assert (np.abs(w) <= W_MAX).all()


def test_gnron_gate_far_near_and_safety_clearance():
    circle = {"kind": "circle", "center": [1.2, 0.0], "radius": 0.5}
    far_obs = make_observation(goal=(4.0, 0.0), obstacles=[circle])
    base = APFController(**escape_params())
    gated = APFEscapeController(**escape_params(use_gnron=True))
    base.act(far_obs)
    gated.act(far_obs)
    assert gated.debug()["gnron_gate"] == pytest.approx(1.0)
    assert gated.debug()["F_rep"] == pytest.approx(base.debug()["F_rep"])

    near_obs = make_observation(goal=(0.5, 0.0), obstacles=[circle])
    base.act(near_obs)
    gated.act(near_obs)
    assert gated.debug()["gnron_gate"] == pytest.approx(0.25)
    assert gated.debug()["F_rep"] == pytest.approx(0.25 * base.debug()["F_rep"])

    close_circle = {"kind": "circle", "center": [0.8, 0.0], "radius": 0.5}
    close_obs = make_observation(goal=(0.5, 0.0), obstacles=[close_circle])
    base.act(close_obs)
    gated.act(close_obs)
    assert gated.debug()["min_clearance"] == pytest.approx(0.1)
    assert gated.debug()["F_rep"] == pytest.approx(base.debug()["F_rep"])


def test_narrow_entry_hysteresis_exit_speed_and_width_fallback():
    walls = [
        {"kind": "linestring", "vertices": [[-2.0, -0.4], [2.0, -0.4]]},
        {"kind": "linestring", "vertices": [[-2.0, 0.4], [2.0, 0.4]]},
    ]
    controller = APFEscapeController(**escape_params(use_narrow=True))
    action = controller.act(make_observation(obstacles=walls))
    debug = controller.debug()
    assert debug["narrow_active"] is True
    assert debug["narrow_width"] == pytest.approx(0.8)
    assert debug["d0_eff"] == pytest.approx(0.32)
    assert action.v == pytest.approx(0.4)

    for step in range(1, 10):
        controller.act(make_observation(obstacles=walls, t=step * 0.1))
    assert controller.debug()["narrow_active"] is True
    controller.act(make_observation(obstacles=(), t=1.0))
    assert controller.debug()["narrow_active"] is False
    assert controller.debug()["d0_eff"] == pytest.approx(1.25)
    assert controller.debug()["narrow_width"] == np.inf


def test_narrow_between_thresholds_keeps_previous_state():
    controller = APFEscapeController(**escape_params(use_narrow=True, narrow_hold=1))
    walls = lambda half_width: [
        {"kind": "linestring", "vertices": [[-2.0, -half_width], [2.0, -half_width]]},
        {"kind": "linestring", "vertices": [[-2.0, half_width], [2.0, half_width]]},
    ]
    controller.act(make_observation(obstacles=walls(0.4)))
    assert controller.debug()["narrow_active"] is True
    controller.act(make_observation(obstacles=walls(0.9), t=0.1))
    assert controller.debug()["narrow_width"] == pytest.approx(1.8)
    assert controller.debug()["narrow_active"] is True


def test_unpassable_narrow_gap_stops_forward_motion():
    walls = [
        {"kind": "linestring", "vertices": [[-2.0, -0.25], [2.0, -0.25]]},
        {"kind": "linestring", "vertices": [[-2.0, 0.25], [2.0, 0.25]]},
    ]
    controller = APFEscapeController(**escape_params(use_narrow=True))
    action = controller.act(make_observation(obstacles=walls))
    assert controller.debug()["narrow_width"] == pytest.approx(0.5)
    assert controller.debug()["narrow_blocked"] is True
    assert action.v == 0.0


def test_stuck_trigger_tie_selects_left_and_holds_direction():
    circle = {"kind": "circle", "center": [1.0, 0.0], "radius": 0.5}
    controller = APFEscapeController(**escape_params(use_escape=True, W=3, N_stuck=2))
    for step in range(5):
        controller.act(make_observation(obstacles=[circle], t=step * 0.1))
    debug = controller.debug()
    assert debug["mode"] == "ESCAPE_LEFT"
    assert debug["escape_side"] == "left"
    assert debug["stuck_count"] == 1
    assert debug["escape_steps"] == 1
    controller.act(make_observation(obstacles=[circle], t=0.5))
    assert controller.debug()["escape_side"] == "left"
    assert controller.debug()["escape_steps"] == 2


def test_escape_recovery_uses_progress_trend_then_returns_normal():
    circle = {"kind": "circle", "center": [1.0, 0.0], "radius": 0.5}
    controller = APFEscapeController(**escape_params(
        use_escape=True,
        W=2,
        N_stuck=1,
        T_hold=2,
        recover_steps=3,
        recover_min_steps_down=2,
        T_recover=2,
    ))
    for step in range(3):
        controller.act(make_observation(obstacles=[circle], t=step * 0.1))
    assert controller.debug()["mode"] == "ESCAPE_LEFT"

    modes = []
    for i, x in enumerate((0.1, 0.2, 0.3, 0.4, 0.5), start=3):
        controller.act(make_observation(obstacles=(), position=(x, 0.0), t=i * 0.1))
        modes.append(controller.debug()["mode"])
    assert "RECOVER" in modes
    assert modes[-1] == "NORMAL"
    assert controller.debug()["escape_steps"] == 0
    assert controller.debug()["mode_switches"] >= 3


def test_escape_max_steps_switches_side_once_then_recovers():
    circle = {"kind": "circle", "center": [1.0, 0.0], "radius": 0.5}
    controller = APFEscapeController(**escape_params(
        use_escape=True,
        W=1,
        N_stuck=1,
        T_hold=99,
        T_escape_max=2,
    ))
    controller.act(make_observation(obstacles=[circle]))
    controller.act(make_observation(obstacles=[circle], t=0.1))
    assert controller.debug()["mode"] == "ESCAPE_LEFT"
    controller.act(make_observation(obstacles=[circle], t=0.2))
    controller.act(make_observation(obstacles=[circle], t=0.3))
    assert controller.debug()["mode"] == "ESCAPE_RIGHT"
    controller.act(make_observation(obstacles=[circle], t=0.4))
    controller.act(make_observation(obstacles=[circle], t=0.5))
    assert controller.debug()["mode"] == "RECOVER"
    assert controller.debug()["escape_count"] == 2


def test_debug_contains_base_and_improvement_fields():
    controller = APFEscapeController(**escape_params(use_escape=True, use_gnron=True, use_narrow=True))
    controller.act(make_observation())
    debug = controller.debug()
    expected = {
        "F_att", "F_rep", "F_norm", "min_clearance", "heading_error",
        "mode", "stuck", "escape_side", "escape_steps", "escape_count",
        "stuck_count", "mode_switches", "narrow_active", "narrow_width",
        "d0_eff", "narrow_blocked", "goal_distance", "gnron_gate",
    }
    assert expected <= debug.keys()
