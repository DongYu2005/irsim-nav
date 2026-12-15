"""nav.multi.stats 的统计函数：和手算 / 教科书数值对照。"""
from __future__ import annotations

import pandas as pd
import pytest

from nav.multi.stats import episodes, holm, mcnemar_exact, paired, wilson


def test_wilson_interval():
    lo, hi = wilson(8, 10)                       # 教科书例子：0.8，Wilson 95% 区间约 [0.49, 0.94]
    assert lo == pytest.approx(0.4902, abs=1e-3) and hi == pytest.approx(0.9433, abs=1e-3)
    assert wilson(0, 10)[0] == pytest.approx(0.0, abs=1e-12) and wilson(10, 10)[1] == pytest.approx(1.0)


def test_mcnemar_exact():
    assert mcnemar_exact(0, 0) == 1.0
    assert mcnemar_exact(5, 0) == pytest.approx(2 / 32)              # 2 × 0.5^5
    assert mcnemar_exact(3, 3) == 1.0
    assert mcnemar_exact(1, 9) == pytest.approx(2 * 11 / 1024)       # 2 × (C(10,0) + C(10,1)) / 2^10


def test_holm():
    assert holm([0.01, 0.04, 0.03]) == pytest.approx([0.03, 0.06, 0.06])


def test_paired_counts():
    rows = []
    for scene, a_ok, b_ok in (("s1", 1, 0), ("s2", 1, 0), ("s3", 0, 1), ("s4", 1, 1)):
        for method, ok in (("A", a_ok), ("B", b_ok)):
            rows.append({"sensing_radius": 4.0, "method": method, "scene_id": f"m3_door_{scene[1:]}", "n_robots": 1,
                         "success": ok, "end_reason": "success" if ok else "timeout", "sim_time": 10.0})
    ep = episodes(pd.DataFrame(rows))
    assert set(ep["family"]) == {"door"}
    t = paired(ep, "A").set_index("vs")
    assert t.loc["B", "best_only"] == 2 and t.loc["B", "other_only"] == 1
