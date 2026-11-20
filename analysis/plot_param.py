"""【桩】参数实验曲线。负责人：天健。"""
from __future__ import annotations

from pathlib import Path
from typing import Sequence


def plot_param_curve(
    runs_csv: Path | str,
    param: str,
    out_png: Path | str,
    metrics: Sequence[str] = ("success_rate", "path_length", "completion_time"),
) -> Path:
    """画"一个参数取三个水平"的实验结果。

    输入
    ----
    runs_csv : results/param/runs.csv。同一种方法跑了三组参数，区别记录在 method_params
               这一列里（JSON 字符串，用 json.loads 解析）。
    param    : 要看的参数名，例如 "predict_time"（DWA）或 "d0"（APF）。
               多车实验的感知半径直接用 sensing_radius 这一列，param 传 "sensing_radius"。
    out_png  : 输出图片路径。
    metrics  : 要画的指标，每个指标一个子图。

    输出：out_png。

    要求
    ----
    - 横轴是参数的三个水平，纵轴是指标；按 scene_type 分成几条线，再加一条全部场景的线；
    - success_rate 画成比例，并在点旁边标"成功次数/总次数"；
    - path_length、completion_time 只统计成功样本，画均值和误差棒（标准差），
      并标出样本数；某个水平没有成功样本时那个点留空，不要画成 0；
    - 图里的文字用英文。

    命令行（建议）
        python -m analysis.plot_param results/param/runs.csv --param predict_time --out figs/param.png
    """
    raise NotImplementedError("plot_param_curve 尚未实现（负责人：天健，见 Issue「作图脚本」）")
