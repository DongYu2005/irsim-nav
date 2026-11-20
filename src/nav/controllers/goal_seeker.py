"""只朝目标走、完全不避障的基线。只用来验证底座（碰撞检测、终止判定、计时、记录）。"""
from __future__ import annotations

import math

from nav.controllers.base import Controller
from nav.types import V_MAX, W_MAX, Action, Observation


def wrap_to_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class GoalSeeker(Controller):
    """ω = k · 航向误差（裁剪到 ±W_MAX）；v = V_MAX · max(cos(航向误差), 0)。

    参数
    ----
    k_heading : 航向误差的比例增益，默认 2.0。
    """

    name = "goal_seeker"

    def __init__(self, k_heading: float = 2.0):
        super().__init__(k_heading=float(k_heading))
        self.k_heading = float(k_heading)

    def act(self, obs: Observation) -> Action:
        dx = obs.goal[0] - obs.pose.x
        dy = obs.goal[1] - obs.pose.y
        err = wrap_to_pi(math.atan2(dy, dx) - obs.pose.theta)
        w = max(-W_MAX, min(W_MAX, self.k_heading * err))
        v = V_MAX * max(math.cos(err), 0.0)
        return Action(v=v, w=w)
