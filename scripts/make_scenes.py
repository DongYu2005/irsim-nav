"""批量生成调参集 / 测试集（负责人：浩文）。

    python scripts/make_scenes.py                     # 测试集 3 类 × 10，调参集 3 类 × 5
    python scripts/make_scenes.py --split tune --n 8  # 只生成调参集，每类 8 个

种子约定（两个集合不重叠）：test 用 0, 1, ..., n-1；tune 用 1000, 1001, ...。
同一个种子重复生成得到逐字节相同的 YAML（meta.json 里的 generator 带 git 短哈希）。
每个集合另外输出一张总览图 <split>/overview.png，方便一眼检查。
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path

from nav.scene_io import draw_scene, load_scene, repo_root
from nav.scenes.generator import SCENE_TYPES, generate

SEED_BASE = {"test": 0, "tune": 1000}
DEFAULT_N = {"test": 10, "tune": 5}


def make_split(split: str, n: int, out_dir: Path) -> list[Path]:
    paths = []
    for scene_type in SCENE_TYPES:
        for k in range(n):
            seed = SEED_BASE[split] + k
            path = generate(scene_type, seed, split, out_dir)
            meta = load_scene(path)
            print(f"  {path.name}: A*={meta.astar_length:.2f} m")
            paths.append(path)
    return paths


def render_overview(paths: list[Path], out_png: Path) -> None:
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    cols = 5
    rows = math.ceil(len(paths) / cols)
    fig = Figure(figsize=(3.2 * cols, 3.4 * rows), dpi=80)
    FigureCanvasAgg(fig)
    for i, p in enumerate(paths):
        ax = fig.add_subplot(rows, cols, i + 1)
        scene = load_scene(p)
        draw_scene(ax, scene)
        ax.set_title(f"{scene.scene_id}  A*={scene.astar_length:.1f}", fontsize=8)
        ax.set_xlabel("")
        ax.set_ylabel("")
        ax.tick_params(labelsize=6)
    fig.tight_layout()
    fig.savefig(out_png)


def main() -> None:
    ap = argparse.ArgumentParser(description="批量生成调参集 / 测试集")
    ap.add_argument("--split", choices=["test", "tune", "both"], default="both")
    ap.add_argument("--n", type=int, default=None, help="每类场景的个数；默认 test 10、tune 5")
    args = ap.parse_args()

    root = repo_root(Path(__file__))
    splits = ["test", "tune"] if args.split == "both" else [args.split]
    for split in splits:
        n = args.n or DEFAULT_N[split]
        if n > 1000 and split == "test":
            raise SystemExit("test 的种子必须 < 1000，否则会和 tune 重叠")
        out_dir = root / "scenes" / split
        print(f"[{split}] 每类 {n} 个 -> {out_dir}")
        paths = make_split(split, n, out_dir)
        render_overview(paths, out_dir / "overview.png")
        print(f"[{split}] 共 {len(paths)} 个场景，总览图 {out_dir / 'overview.png'}")


if __name__ == "__main__":
    main()
