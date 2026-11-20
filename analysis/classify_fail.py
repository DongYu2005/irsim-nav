"""【桩】失败分类。负责人：天健。"""
from __future__ import annotations

from pathlib import Path

import pandas as pd

FAIL_LABELS = ("collision", "stall", "timeout", "detour", "ok", "error")


def classify_run(row: "pd.Series", results_dir: Path | str) -> str:
    """给 runs.csv 的一行（一辆车的一个回合）打一个分类标签。

    输入
    ----
    row         : runs.csv 的一行。
    results_dir : runs.csv 所在目录。轨迹文件是 results_dir / row["traj_file"]，
                  用 `np.load(path)` 读，里面有 t, x, y, theta, v_cmd, w_cmd, v, w,
                  decision_ms, clipped 这些等长数组（最后一行是终止位姿，命令列是 NaN）。

    输出：FAIL_LABELS 里的一个字符串。

    分类规则（按这个优先级从上到下判断，命中就返回）
    ----
    1. "error"     : end_reason == "error"。
    2. "collision" : end_reason == "collision"。（撞的是障碍还是车看 collision_with。）
    3. "stall"     : 停滞。回合没有成功，并且**最后 10 秒的位移 < 0.3 m**
                     （位移 = 结束时刻的位置与 10 秒前位置的直线距离；回合不足 10 秒时
                     用起点）。典型情况：APF 陷在局部最小值、DWA 在 U 形里停住。
    4. "timeout"   : end_reason == "timeout" 但不满足停滞（一直在动，例如来回振荡或绕圈）。
    5. "detour"    : 绕远。成功了，但 path_length > 1.5 × astar_length
                     （astar_length 为空时跳过这条）。
    6. "ok"        : 成功且不绕远。
    """
    raise NotImplementedError("classify_run 尚未实现（负责人：天健，见 Issue「结果统计和失败分类脚本」）")


def classify(runs_csv: Path | str) -> pd.DataFrame:
    """对整个 runs.csv 分类。

    输出：原表加一列 "fail_label"。另外打印 method × fail_label 的计数表。
    用真实数据重跑后，至少挑一个失败案例，定位到具体的 scene_id，并配轨迹图说明原因。

    命令行（建议）：python -m analysis.classify_fail results/main/runs.csv
    """
    raise NotImplementedError("classify 尚未实现（负责人：天健，见 Issue「结果统计和失败分类脚本」）")
