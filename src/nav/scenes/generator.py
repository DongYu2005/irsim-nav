"""【桩】场景生成器。负责人：浩文。

实现后 tests/test_generator.py 会自动从 skip 变成真正运行。
"""
from __future__ import annotations

from pathlib import Path

SCENE_TYPES = ("random", "u_shape", "narrow")


def generate(scene_type: str, seed: int, split: str, out_dir: Path) -> Path:
    """生成一个单车场景，写出 YAML + meta.json + 预览图，返回 YAML 的路径。

    参数
    ----
    scene_type : "random" | "u_shape" | "narrow"
    seed       : 随机种子。**相同的 (scene_type, seed, split) 必须生成逐字节相同的文件**
                 （用 `np.random.default_rng(seed)`，不要用全局随机状态；不要把时间戳写进文件）。
    split      : "tune" | "test"。调参集和测试集的种子不能重叠，建议 tune 用 1000 以后的种子。
    out_dir    : 输出目录，一般是 scenes/tune 或 scenes/test。

    返回
    ----
    <out_dir>/<scene_id>.yaml，其中 scene_id = f"{scene_type}_{split}_{seed:03d}"，
    例如 u_shape_test_003。同目录下还有 <scene_id>.meta.json 和 <scene_id>.png。

    怎么写文件（底座已经提供，直接调用）
    ----
        from nav.scene_io import make_world_yaml, write_scene
        world = make_world_yaml(obstacles, robots=[{"start": [x, y, theta], "goal": [gx, gy]}])
        path = write_scene(out_dir, scene_id, world, scene_type=..., split=..., seed=seed,
                           generator=f"nav.scenes.generator@{git短哈希}",
                           feasible=ok, astar_length=length)
    `obstacles` 是形状描述的列表（格式见 nav.geometry 的模块说明：circle / rectangle /
    polygon / linestring）。边界墙由 make_world_yaml 自动加，不要自己加。

    必须满足
    ----
    - 场地 20 m × 20 m；起点、终点都在场地内，离边界和任何障碍表面至少 0.5 m；
    - 起点到终点的直线距离不小于 12 m；
    - 生成后调用 `nav.scenes.feasibility.check()`，**只保留 feasible=True 的场景**：
      不可行就用同一个 rng 继续采样重试（这样仍然是确定性的），超过重试上限就抛异常；
    - meta.json 里的 astar_length 用 feasibility.check 返回的值。

    三类场景的参数范围（建议值，可以调整，调整后请更新这段说明）
    ----
    random（随机障碍）
        - 障碍 8~15 个，圆和矩形各约一半；
        - 圆半径 0.3~1.0 m；矩形边长 0.5~2.0 m，朝向任意；
        - 障碍之间允许重叠，但不能盖住起点和终点（留 0.5 m 余量）；
        - 起点在左下角区域 [1, 4] × [1, 4]，终点在右上角区域 [16, 19] × [16, 19]，朝向随机。

    u_shape（U 形陷阱）
        - 一个由三段墙组成的 U 形障碍，墙厚 0.3 m；
        - U 的开口朝向起点一侧（背对目标），目标在 U 的后方，起点到目标的连线穿过 U 的内部；
        - U 的开口宽 2~5 m，深 2~4 m；整体可以绕中心旋转 ±30°；
        - 可以另加 0~4 个小的随机障碍。

    narrow（狭窄通道）
        - 一堵贯穿场地的墙（墙厚 0.3~0.5 m），把起点和终点隔开，墙上开一扇门；
        - 门宽 0.7~1.2 m（车直径 0.4 m，再窄就不可行了）；
        - 门的位置沿墙随机，起点、终点不必正对着门；
        - 可选：把一扇门换成一段长 1~4 m 的走廊。

    验收（tests/test_generator.py）
    ----
    对每个类型生成 3 个场景：feasible=True；起点和终点不在障碍里、都在场地内；
    相同种子生成的结果完全一致。
    """
    raise NotImplementedError("generate 尚未实现（负责人：浩文，见 Issue「场景生成器和可行性检查」）")
