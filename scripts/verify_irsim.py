"""任务书第 9 节：写正式代码前对 IR-SIM 行为的本地验证。

运行：python scripts/verify_irsim.py
结论已整理进 docs/interface.md 的附录。脚本本身不依赖 src/nav。
"""
from __future__ import annotations

import math
import statistics
import tempfile
import time
from pathlib import Path

import numpy as np
import yaml

import irsim

WALL = {
    "shape": {"name": "linestring", "vertices": [[0, 0], [20, 0], [20, 20], [0, 20], [0, 0]]},
    "state": [0, 0, 0],
}


def robot(state, goal, **extra):
    d = {
        "kinematics": {"name": "diff"},
        "shape": {"name": "circle", "radius": 0.2},
        "state": list(state),
        "goal": list(goal),
        "vel_min": [0, -1.5],
        "vel_max": [1, 1.5],
        "goal_threshold": 0.3,
    }
    d.update(extra)
    return d


def write_world(tmp: Path, name: str, robots, obstacles) -> str:
    world = {
        "world": {
            "height": 20,
            "width": 20,
            "step_time": 0.1,
            "sample_time": 0.1,
            "offset": [0, 0],
            "collision_mode": "stop",
            "control_mode": "auto",
        },
        "robot": robots,
        "obstacle": obstacles,
    }
    path = (tmp / f"{name}.yaml").resolve()
    path.write_text(yaml.safe_dump(world, sort_keys=False), encoding="utf-8")
    return str(path)


def make(path, **kw):
    return irsim.make(path, headless=True, log_level="ERROR", **kw)


def check1(tmp):
    import matplotlib.pyplot as plt

    p = write_world(tmp, "c1", [robot([2, 2, 0], [18, 2, 0])], [WALL])
    env = make(p)
    figs_before = plt.get_fignums()
    for _ in range(10):
        env.step([[1.0, 0.0]], action_id=0)
    x = float(env.robot_list[0].state[0, 0])
    print(f"[1] headless: fignums={figs_before}, env_plot={env._env_plot!r}, "
          f"x after 10 steps of v=1: {x:.4f} (expect 3.0), env.time={env.time:.2f}")
    env.end()


def check2(tmp):
    p = write_world(tmp, "c2", [robot([8, 10, 0], [12, 10, 0]), robot([12, 10, math.pi], [8, 10, 0])], [WALL])
    env = make(p)
    for k in range(60):
        env.step([[1.0, 0.0], [1.0, 0.0]], action_id=0)
        r0, r1 = env.robot_list
        if r0.collision or r1.collision:
            d = float(np.linalg.norm(r0.state[:2, 0] - r1.state[:2, 0]))
            print(f"[2] robot-robot: step {k + 1}: collision flags = ({r0.collision}, {r1.collision}), "
                  f"stop flags = ({r0.stop_flag}, {r1.stop_flag}), center dist = {d:.4f} (2r = 0.4)")
            x_before = float(r0.state[0, 0])
            env.step([[1.0, 0.0], [1.0, 0.0]], action_id=0)
            print(f"    after one more step: r0 moved {float(r0.state[0, 0]) - x_before:.4f} m, "
                  f"collision flags = ({r0.collision}, {r1.collision})")
            break
    else:
        print("[2] robot-robot: NO collision flag within 60 steps")
    env.end()


def check3(tmp):
    # 起点离目标 1.0 m，目标带一个与车头完全不同的朝向
    p = write_world(tmp, "c3", [robot([5, 5, 0], [6, 5, 2.0])], [WALL])
    env = make(p)
    r = env.robot_list[0]
    print(f"[3] arrive_mode={r.arrive_mode!r}, goal_threshold={r.goal_threshold}, goal={np.round(r.goal.flatten(), 3).tolist()}")
    for k in range(20):
        env.step([[0.5, 0.0]], action_id=0)
        d = float(np.linalg.norm(r.state[:2, 0] - np.array([6.0, 5.0])))
        if r.arrive:
            print(f"    arrive=True first at step {k + 1}, dist={d:.4f}, theta={float(r.state[2, 0]):.3f} (goal theta 2.0)")
            x0 = float(r.state[0, 0])
            env.step([[0.5, 0.0]], action_id=0)
            print(f"    robot keeps moving after arrive? moved {float(r.state[0, 0]) - x0:.4f} m (arrive now {r.arrive})")
            break
        else:
            last = d
    else:
        print("    never arrived")
    env.end()


def check4(tmp):
    p = write_world(tmp, "c4", [robot([5, 5, 0], [18, 18, 0])], [WALL])
    env = make(p)
    r = env.robot_list[0]
    print(f"[4] vel_min={r.vel_min.flatten().tolist()}, vel_max={r.vel_max.flatten().tolist()}, "
          f"acce={r.info.acce.flatten().tolist()}, kf.noise={r.kf.noise}")
    for cmd in ([2.0, 3.0], [-1.0, -3.0], [1.0, 1.5], [0.0, 0.0], [1.0, 0.0]):
        s0 = r.state[:, 0].copy()
        env.step([cmd], action_id=0)
        s1 = r.state[:, 0].copy()
        moved = float(np.linalg.norm(s1[:2] - s0[:2]))
        print(f"    cmd={cmd} -> velocity={np.round(r.velocity.flatten(), 4).tolist()}, "
              f"moved={moved:.4f} m, dtheta={float(s1[2] - s0[2]):+.4f} rad")
    # 确定性：两次相同的仿真结果是否逐位相同
    outs = []
    for _ in range(2):
        e = make(p)
        for k in range(50):
            e.step([[0.8, 0.3 * math.sin(k / 5)]], action_id=0)
        outs.append(e.robot_list[0].state[:, 0].copy())
        e.end()
    print(f"    deterministic (bitwise equal over 2 runs): {bool(np.array_equal(outs[0], outs[1]))}")
    env.end()


def check5(tmp):
    obs = [
        WALL,
        {"shape": {"name": "circle", "radius": 1.0}, "state": [5, 5, 0]},
        {"shape": {"name": "rectangle", "length": 2.0, "width": 1.0}, "state": [10, 10, math.pi / 2]},
        {"shape": {"name": "polygon", "vertices": [[14, 14], [16, 14], [15, 16]]}},
        {"shape": {"name": "linestring", "vertices": [[3, 12], [6, 12]]}, "state": [0, 0, 0]},
    ]
    p = write_world(tmp, "c5", [robot([19, 3, 0], [19.9, 3, 0])], obs)
    env = make(p)
    print("[5] obstacle geometries (world frame?):")
    for o, info in zip(env.obstacle_list, env.get_obstacle_info_list()):
        g = o.geometry
        print(f"    {o.name:12s} shape={o.shape:10s} type={g.geom_type:10s} "
              f"bounds={np.round(g.bounds, 3).tolist()} info.center={np.round(info.center.flatten(), 3).tolist()} "
              f"info.radius={info.radius:.3f} static={o.static}")
    r = env.robot_list[0]
    print(f"    robot geometry: {r.geometry.geom_type}, n_vertices={len(r.geometry.exterior.coords)}, "
          f"area={r.geometry.area:.6f} (true circle {math.pi * 0.04:.6f})")
    # 朝右边界墙 x=20 开
    for k in range(30):
        env.step([[1.0, 0.0]], action_id=0)
        if r.collision:
            print(f"    drove into boundary linestring: collision=True at step {k + 1}, x={float(r.state[0, 0]):.3f} "
                  f"(x + r = {float(r.state[0, 0]) + 0.2:.3f}, wall at 20)")
            break
    else:
        print(f"    boundary wall NOT detected, x={float(r.state[0, 0]):.3f}")
    env.end()


def check6(tmp):
    robots = [robot([2, 2, 0], [18, 2, 0]), robot([2, 6, 0], [18, 6, 0]), robot([2, 10, 0], [18, 10, 0])]
    p = write_world(tmp, "c6", robots, [WALL])
    acts = [[1.0, 0.0], [0.5, 0.0], [0.2, 0.0]]

    def xs(env):
        return [round(float(r.state[0, 0]), 4) for r in env.robot_list]

    env = make(p)
    print(f"[6] robot names={[r.name for r in env.robot_list]}, ids={[r.id for r in env.robot_list]}, "
          f"obstacle ids={[o.id for o in env.obstacle_list]}")
    env.step(acts, action_id=0)
    print(f"    list + action_id=0          -> x = {xs(env)} (expect [2.1, 2.05, 2.02])")
    env.end()

    env = make(p)
    env.step(acts)
    print(f"    list, no action_id          -> x = {xs(env)}")
    env.end()

    env = make(p)
    env.step([np.array([[1.0], [0.0]]), np.array([[0.5], [0.0]]), np.array([[0.2], [0.0]])], action_id=[0, 1, 2])
    print(f"    list of (2,1) arrays + ids  -> x = {xs(env)}")
    env.end()

    env = make(p)
    names = [r.name for r in env.robot_list]
    env.step({n: a for n, a in zip(names, acts)})
    print(f"    dict by name                -> x = {xs(env)}")
    env.end()


def check7(tmp):
    rng = np.random.default_rng(0)
    obs = [WALL]
    for i in range(20):
        x, y = rng.uniform(3, 17, size=2)
        if i % 2 == 0:
            obs.append({"shape": {"name": "circle", "radius": float(rng.uniform(0.3, 0.8))}, "state": [float(x), float(y), 0]})
        else:
            obs.append({"shape": {"name": "rectangle", "length": float(rng.uniform(0.5, 1.5)), "width": float(rng.uniform(0.5, 1.5))},
                        "state": [float(x), float(y), float(rng.uniform(0, 3))]})
    p = write_world(tmp, "c7", [robot([1, 1, 0], [19, 19, 0])], obs)
    t0 = time.perf_counter()
    env = make(p)
    t_make = (time.perf_counter() - t0) * 1e3
    ts = []
    for k in range(300):
        a = [[0.3, 0.5 * math.sin(k / 10)]]
        t0 = time.perf_counter()
        env.step(a, action_id=0)
        ts.append((time.perf_counter() - t0) * 1e3)
        if env.robot_list[0].collision:
            break
    ts.sort()
    print(f"[7] 20 obstacles + wall, 1 robot, headless: make={t_make:.1f} ms; env.step over {len(ts)} steps: "
          f"mean={statistics.mean(ts):.3f} ms, median={statistics.median(ts):.3f} ms, "
          f"p95={ts[int(0.95 * len(ts)) - 1]:.3f} ms, max={ts[-1]:.3f} ms")
    env.end()


if __name__ == "__main__":
    print(f"irsim {irsim.__version__}")
    with tempfile.TemporaryDirectory() as d:
        tmp = Path(d)
        for fn in (check1, check2, check3, check4, check5, check6, check7):
            try:
                fn(tmp)
            except Exception as e:  # noqa: BLE001
                print(f"{fn.__name__} FAILED: {type(e).__name__}: {e}")
