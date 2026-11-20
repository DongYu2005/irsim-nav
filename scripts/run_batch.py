"""批量运行，不开窗口（任务书 6.5）。

    python scripts/run_batch.py --config configs/experiments/smoke.yaml
    python scripts/run_batch.py --config configs/experiments/smoke.yaml --out results/sample --overwrite

结果写到 results/<实验名>/：runs.csv、env.json、traj/。
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path

os.environ.setdefault("MPLBACKEND", "Agg")      # 批量实验不需要任何窗口

from nav.runner import run_batch  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser(description="按实验配置批量运行")
    ap.add_argument("--config", required=True, type=Path, help="configs/experiments/*.yaml")
    ap.add_argument("--out", type=Path, default=None, help="输出目录，默认 results/<实验名>")
    ap.add_argument("--workers", type=int, default=None, help="并行进程数，覆盖配置里的 workers")
    ap.add_argument("--overwrite", action="store_true", help="输出目录已有结果时，先归档到 results/_archive/ 再重跑")
    args = ap.parse_args()
    run_batch(args.config, args.out, workers=args.workers, overwrite=args.overwrite)


if __name__ == "__main__":      # Windows 多进程是 spawn 方式，入口必须有这一行
    main()
