"""带窗口跑一个场景，实时显示轨迹（任务书 6.5）。

    python scripts/run_demo.py --scene scenes/sample/u_shape_demo.yaml --method dwa
    python scripts/run_demo.py --scene scenes/sample/random_demo.yaml --method dwa --save-ani
    python scripts/run_demo.py --scene scenes/sample/random_demo.yaml --method dwa --no-display   # 只测耗时

结束后打印每辆车的结果和单步决策耗时。
"""
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from nav.controllers.registry import REGISTRY, load_method_params, make_controller
from nav.env_wrapper import NavEnv
from nav.scene_io import load_scene
from nav.types import MAX_TIME


def main() -> None:
    ap = argparse.ArgumentParser(description="带窗口跑一个场景")
    ap.add_argument("--scene", required=True, type=Path, help="场景 YAML 的路径")
    ap.add_argument("--method", required=True, choices=sorted(REGISTRY), help="方法名")
    ap.add_argument("--params", type=Path, default=None, help="参数文件；不给就用 configs/methods/<method>_default.yaml")
    ap.add_argument("--save-ani", action="store_true", help="结束时保存动画（gif）")
    ap.add_argument("--no-display", action="store_true", help="不开窗口（只看结果和耗时）")
    ap.add_argument("--max-time", type=float, default=MAX_TIME, help="超时上限，秒")
    ap.add_argument("--sensing-radius", type=float, default=None, help="多车感知半径，米；不给表示不限")
    args = ap.parse_args()

    scene = load_scene(args.scene.resolve())
    params_file = args.params.resolve() if args.params else None
    params = load_method_params(args.method, params_file)
    controllers = [make_controller(args.method, params) for _ in range(scene.n_robots)]

    print(f"场景 {scene.scene_id}（{scene.scene_type}，{scene.n_robots} 辆车），方法 {args.method}，参数 {params}")
    env = NavEnv(
        scene, sensing_radius=args.sensing_radius, max_time=args.max_time,
        display=not args.no_display, save_ani=args.save_ani,
    )
    try:
        for i, c in enumerate(controllers):
            c.reset(scene, i)
        while not env.done:
            env.step(controllers)
        results = env.results()
    finally:
        ani_dir = env.animation_dir() if args.save_ani else None
        env.close(ending_time=2.0)

    for r in results:
        line = (f"  robot {r.robot_id}: {r.end_reason}"
                + (f"（撞到 {r.collision_with}，来源 {r.collision_source}）" if r.end_reason == "collision" else "")
                + f"，{r.steps} 步 / {r.sim_time:.1f} s，路径 {r.path_length:.2f} m，最小净空 {r.min_clearance:.3f} m，"
                  f"裁剪 {r.n_clipped} 步")
        print(line)
        if len(r.decision_ms):
            ms = r.decision_ms
            print(f"    单步决策耗时：均值 {np.mean(ms):.3f} ms，中位数 {np.median(ms):.3f} ms，"
                  f"p95 {np.percentile(ms, 95):.3f} ms，最大 {np.max(ms):.3f} ms")
    if ani_dir:
        print(f"动画保存在 {ani_dir}")


if __name__ == "__main__":
    main()
