"""多车扩展：全局路径规划、路径跟踪 DWA、预约式协商。"""
from __future__ import annotations

import numpy as np
import pytest

from conftest import SAMPLE_DIR
from nav.controllers.registry import REGISTRY, load_method_params
from nav.multi.controllers import MULTI_CONTROLLERS
from nav.multi.planner import plan_path
from nav.multi.report import summarize
from nav.runner import run_batch, run_episode
from nav.scene_io import load_scene

NAMES = ["mr_naive", "mr_right", "mr_prio_id", "mr_prio_dist", "mr_fcfs", "mr_fcfs_cell", "mr_fcfs_nolock",
         "mr_prio_id2", "mr_prio_dist2", "mr_fcfs2", "mr_fcfs_ext", "mr_fcfs_yield",
         "mr_prio_id3", "mr_fcfs3"]
DOOR_SWAP = SAMPLE_DIR / "multi_door_swap.yaml"


def test_registered_with_shared_params():
    assert [c.name for c in MULTI_CONTROLLERS] == NAMES
    base = load_method_params("mr_naive")
    assert base["lookahead"] > 1.0 * base["predict_time"]          # 前视点要在预测轨迹够不着的地方
    for name in NAMES:
        assert name in REGISTRY
        assert load_method_params(name) == base                    # 一族方法共用 dwa_multi.yaml
        REGISTRY[name](**base)


def test_plan_goes_through_the_door():
    scene = load_scene(SAMPLE_DIR / "narrow_demo.yaml")
    spec = scene.robots[0]
    path = plan_path(scene.obstacles, spec.start[:2], spec.goal, scene.robot_radius, margin=0.1)
    assert path is not None
    np.testing.assert_allclose(path[0], spec.start[:2])
    np.testing.assert_allclose(path[-1], spec.goal)
    assert np.hypot(*np.diff(path, axis=0).T).max() <= 0.1 + 1e-9  # 等间距
    assert (scene.obstacles.distance(path[1:-1]) >= scene.robot_radius + 0.1 - 0.08).all()
    at_wall = path[np.abs(path[:, 0] - 10.0) < 0.15]
    assert len(at_wall) and (np.abs(at_wall[:, 1] - 10.0) < 0.15).all()    # 从门的中间穿过，不贴门框
    again = plan_path(scene.obstacles, spec.start[:2], spec.goal, scene.robot_radius, margin=0.1)
    np.testing.assert_array_equal(path, again)                      # 确定性


def test_plan_returns_none_when_blocked(make_scene):
    scene = make_scene(
        "sealed", [{"kind": "rectangle", "center": [10.0, 10.0], "length": 0.4, "width": 20.0}],
        [{"start": [3.0, 10.0, 0.0], "goal": [17.0, 10.0]}], scene_type="narrow",
    )
    assert plan_path(scene.obstacles, (3.0, 10.0), (17.0, 10.0), scene.robot_radius) is None
    (r,) = run_episode(scene, "mr_naive", load_method_params("mr_naive"), max_time=5.0)
    assert r.end_reason == "timeout"                                # 退化成直线，被 DWA 挡在墙前，不会撞


def test_path_following_escapes_the_u_trap():
    """基础 DWA 在 U 形里会停住；有了全局路径，同一个 DWA 能绕出来。"""
    (r,) = run_episode(SAMPLE_DIR / "u_shape_demo.yaml", "mr_naive", load_method_params("mr_naive"))
    assert r.end_reason == "success" and r.n_clipped == 0


def test_naive_deadlocks_at_the_door_without_collision():
    results = run_episode(DOOR_SWAP, "mr_naive", load_method_params("mr_naive"), max_time=40.0)
    assert [r.end_reason for r in results] == ["timeout", "timeout"]
    assert min(r.min_robot_clearance for r in results) > 0.0


@pytest.mark.parametrize("name", ["mr_prio_id", "mr_prio_dist", "mr_fcfs", "mr_fcfs_cell"])
def test_reservation_resolves_the_door_swap(name):
    results = run_episode(DOOR_SWAP, name, load_method_params(name))
    assert [r.end_reason for r in results] == ["success", "success"]
    assert min(r.min_robot_clearance for r in results) > 0.0
    # 两车比较的是同一对消息，所以任何一步都不会出现"互相让"
    yields = [{d["step"] for d in r.debug if d.get("yield_to")} for r in results]
    assert yields[0] or yields[1]
    assert not (yields[0] & yields[1])


def test_fcfs_without_lock_flips_and_deadlocks():
    """对照组：不加锁时，赢家穿过门后胜负翻转，两车卡在门口。"""
    results = run_episode(DOOR_SWAP, "mr_fcfs_nolock", load_method_params("mr_fcfs_nolock"), max_time=60.0)
    assert [r.end_reason for r in results] == ["timeout", "timeout"]
    assert all(any(d.get("yield_to") for d in r.debug) for r in results)   # 两辆车都当过让行的一方


def test_messages_only_within_sensing_radius():
    far = run_episode(DOOR_SWAP, "mr_fcfs", load_method_params("mr_fcfs"), max_time=1.0, sensing_radius=1.0)
    assert not any(d.get("yield_to") for r in far for d in r.debug)        # 相距 6 m，听不到对方


def test_report_summary(root, tmp_path):
    cfg = {
        "name": "mr_t", "scenes": ["scenes/sample/multi_door_swap.yaml"], "split": "sample",
        "methods": [{"name": "mr_naive"}, {"name": "mr_prio_id"}],
        "sensing_radius": 4.0, "max_time": 30, "workers": 1, "save_traj": False,
    }
    import pandas as pd

    df = pd.read_csv(run_batch(cfg, tmp_path / "o", root=root, verbose=False), encoding="utf-8")
    table = summarize(df).set_index("method")
    assert list(table.columns) == ["sensing_radius", "all_ok", "robots_ok", "collided", "timeout", "makespan", "min_gap"]
    assert table.loc["mr_naive", "all_ok"] == "0/1" and table.loc["mr_naive", "timeout"] == 2
    assert table.loc["mr_prio_id", "all_ok"] == "1/1" and table.loc["mr_prio_id", "robots_ok"] == "2/2"


def test_claim_extends_through_the_corridor(root):
    """预约延伸：预约范围的末端落在走廊里时，声明一直延伸到走廊出口之外。"""
    from nav.types import Observation, Pose

    scene = load_scene(root / "scenes" / "multi" / "mr_corridor4m.yaml")        # 走廊在 x ∈ [8, 12]
    spec = scene.robots[0]                                                      # 从 (5, 10) 向右
    params = load_method_params("mr_fcfs")
    obs = Observation(t=0.0, robot_id=0, pose=Pose(6.0, 10.0, 0.0), velocity=(0.0, 0.0), goal=spec.goal,
                      radius=scene.robot_radius, obstacles=scene.obstacles, neighbors=())
    reach = {}
    for name in ("mr_fcfs", "mr_fcfs_ext"):
        c = REGISTRY[name](**params)
        c.reset(scene, 0)
        c.act(obs)                                                              # 车在 x = 6，离走廊入口 2 m
        reach[name] = max((cell[0] + 1) * c.cell_size for cell in c._intent(obs, np.array([6.0, 10.0])))
    assert reach["mr_fcfs"] < 9.5                 # 不延伸：只声明到前方 2.5 m，够不到走廊中段
    assert reach["mr_fcfs_ext"] > 12.0            # 延伸：整条走廊都声明了


def test_active_yield_solves_door_swap_and_moves_aside():
    results = run_episode(DOOR_SWAP, "mr_fcfs2", load_method_params("mr_fcfs2"), sensing_radius=4.0)
    assert [r.end_reason for r in results] == ["success", "success"]
    assert any(d.get("evade") for r in results for d in r.debug)                # 让行的一方确实挪开过
    assert min(r.min_robot_clearance for r in results) > 0.0


@pytest.mark.parametrize("name", ["mr_prio_id3", "mr_fcfs3"])
def test_retreat_solves_corridor_at_small_sensing_radius(root, name):
    """感知半径 2 m：两车都进了走廊才听到对方。让行的一方掉头沿来路退出走廊，两车都到达、不碰撞。
    第二轮的方法在这里死锁。场景是第三轮的开发集（split=tune）。"""
    scene = root / "scenes" / "multi3_dev" / "m3_corridor_000.yaml"
    results = run_episode(scene, name, load_method_params(name), sensing_radius=2.0)
    assert [r.end_reason for r in results] == ["success", "success"]
    assert any(d.get("retreat") for r in results for d in r.debug)              # 确实有一方倒退过
    assert min(r.min_robot_clearance for r in results) > 0.0
    old = run_episode(scene, "mr_fcfs2", load_method_params("mr_fcfs2"), sensing_radius=2.0, max_time=60.0)
    assert any(r.end_reason == "timeout" for r in old)


def test_round3_mechanisms_do_not_touch_older_methods():
    """第三轮的机制只在 retreat=True 的方法里生效，旧方法的类属性不变。"""
    by_name = {c.name: c for c in MULTI_CONTROLLERS}
    assert [n for n, c in by_name.items() if c.retreat] == ["mr_prio_id3", "mr_fcfs3"]
    for n in ("mr_prio_id3", "mr_fcfs3"):
        c = by_name[n]
        assert c.active_yield and c.extend_narrow and c.sticky
