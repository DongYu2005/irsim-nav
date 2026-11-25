"""DWA（动态窗口法）核心，v0。

改写自 PythonRobotics 的
PathPlanning/DynamicWindowApproach/dynamic_window_approach.py（MIT 许可证，
上游提交号见 docs/SOURCES.md）。沿用的是它的整体流程：动态窗口 -> 采样 (v, ω) ->
前向预测 -> 三项代价 -> 取最小。与上游不同的地方：

1. 速度范围 v ∈ [0, 1]、ω ∈ [−1.5, 1.5]，不能倒车（上游最低 −0.5 m/s）。
2. 车半径 0.2 m；障碍距离用 ObstacleMap.distance（上游是点障碍）。
3. 运动模型与 IR-SIM 的差速模型逐步一致：先用旧朝向走一步，再更新朝向
   （上游是先转后走），预测步长 dt 等于控制周期。
4. 三项代价各自归一化到 [0, 1] 后加权求和（上游不归一化，障碍代价是 1/min_r）。
5. 邻居车当成"当前位置的静止圆"（扩展里的"朴素 DWA"）。
6. 去掉了上游的 robot_stuck_flag_cons 防卡死转向。所有候选都无效时返回 (0, 0)，
   debug() 里 stuck=True。**这里不实现任何脱困策略**，那是改进项。
7. 所有候选一次性用 numpy 向量化计算（上游是双重 for 循环）。
"""
from __future__ import annotations

import math

import numpy as np

from nav.controllers.base import Controller
from nav.types import V_MAX, V_MIN, W_MAX, Action, Observation


def _samples(lo: float, hi: float, res: float) -> np.ndarray:
    """[lo, hi] 上间隔 res 的采样点，两个端点都包含。"""
    if hi <= lo + 1e-12:
        return np.array([lo])
    n = int(math.floor((hi - lo) / res + 1e-9))
    vals = lo + res * np.arange(n + 1)
    if hi - vals[-1] > 1e-9:
        vals = np.append(vals, hi)
    return vals


class DWAController(Controller):
    """动态窗口法。

    参数（全部必须显式给出，默认值在 configs/methods/dwa_default.yaml）
    ----
    max_accel, max_dyaw : 线加速度 [m/s²] 和角加速度 [rad/s²] 上限。只用来计算动态窗口，
        是算法内部参数，环境本身不限制加速度。
    v_res, w_res : 速度采样分辨率 [m/s]、[rad/s]。
    predict_time : 前向预测时长 [s]。
    dt : 预测步长 [s]，应等于控制周期 0.1。
    heading_gain, clearance_gain, velocity_gain : 三项代价的权重。
    clearance_cap : 净空饱和值 [m]。净空超过它的轨迹，障碍代价都是 0。
    safety_margin : 安全余量 [m]。预测轨迹上任一点的"距离 − 半径 − 安全余量" ≤ 0 就丢弃。

    代价（越小越好，各项都在 [0, 1]）
    ----
    heading   = |预测终点处朝向与"终点→目标"方向的夹角| / π
    clearance = 1 − min(轨迹最小净空, clearance_cap) / clearance_cap
                其中 净空 = 到最近障碍（含邻居车）的距离 − 半径 − 安全余量
    velocity  = (V_MAX − v) / V_MAX
    total     = heading_gain·heading + clearance_gain·clearance + velocity_gain·velocity
    """

    name = "dwa"

    def __init__(
        self,
        *,
        max_accel: float,
        max_dyaw: float,
        v_res: float,
        w_res: float,
        predict_time: float,
        dt: float,
        heading_gain: float,
        clearance_gain: float,
        velocity_gain: float,
        clearance_cap: float,
        safety_margin: float,
    ):
        super().__init__(
            max_accel=float(max_accel),
            max_dyaw=float(max_dyaw),
            v_res=float(v_res),
            w_res=float(w_res),
            predict_time=float(predict_time),
            dt=float(dt),
            heading_gain=float(heading_gain),
            clearance_gain=float(clearance_gain),
            velocity_gain=float(velocity_gain),
            clearance_cap=float(clearance_cap),
            safety_margin=float(safety_margin),
        )
        for k, v in self.params.items():
            setattr(self, k, v)
        if min(self.v_res, self.w_res, self.dt, self.predict_time, self.clearance_cap) <= 0:
            raise ValueError("v_res、w_res、dt、predict_time、clearance_cap 必须为正")
        self.n_steps = max(1, int(round(self.predict_time / self.dt)))
        self._debug: dict = {}

    def reset(self, scene, robot_id: int) -> None:
        self._debug = {}

    # ------------------------------------------------------------------ #
    def dynamic_window(self, v: float, w: float) -> tuple[float, float, float, float]:
        """(v_lo, v_hi, w_lo, w_hi)：速度约束与"当前速度 ± 加速度·dt"的交集。"""
        v = min(max(v, V_MIN), V_MAX)
        w = min(max(w, -W_MAX), W_MAX)
        return (
            max(V_MIN, v - self.max_accel * self.dt),
            min(V_MAX, v + self.max_accel * self.dt),
            max(-W_MAX, w - self.max_dyaw * self.dt),
            min(W_MAX, w + self.max_dyaw * self.dt),
        )

    def predict(self, x: float, y: float, theta: float, v: np.ndarray, w: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """对 K 个候选 (v, w) 做恒速前向预测。

        返回 (xy[K, T, 2], theta_end[K])，T = n_steps，第 0 列是走完第一步后的位置。
        与 IR-SIM 的差速模型一致：x += v·cos(θ)·dt，y += v·sin(θ)·dt，然后 θ += ω·dt。
        """
        k = np.arange(self.n_steps)                         # 第 k 步开始时已转过 k·ω·dt
        th = theta + w[:, None] * (k[None, :] * self.dt)    # [K, T]
        xs = x + np.cumsum(v[:, None] * np.cos(th) * self.dt, axis=1)
        ys = y + np.cumsum(v[:, None] * np.sin(th) * self.dt, axis=1)
        return np.stack([xs, ys], axis=-1), theta + w * (self.n_steps * self.dt)

    # ------------------------------------------------------------------ #
    def act(self, obs: Observation) -> Action:
        v_lo, v_hi, w_lo, w_hi = self.dynamic_window(*obs.velocity)
        vs = _samples(v_lo, v_hi, self.v_res)
        ws = _samples(w_lo, w_hi, self.w_res)
        v = np.repeat(vs, len(ws))
        w = np.tile(ws, len(vs))

        xy, th_end = self.predict(obs.pose.x, obs.pose.y, obs.pose.theta, v, w)
        K, T = xy.shape[:2]

        # 净空：到静态障碍和邻居车（当成静止圆）的最小距离，减去半径和安全余量
        dist = obs.obstacles.distance(xy.reshape(-1, 2)).reshape(K, T)
        for nb in obs.neighbors:
            d_nb = np.hypot(xy[..., 0] - nb.pose.x, xy[..., 1] - nb.pose.y) - nb.radius
            dist = np.minimum(dist, d_nb)
        extras = self.extra_discs(obs)
        if extras is not None and len(extras):
            ex = np.asarray(extras, dtype=float).reshape(-1, 3)
            d_ex = np.hypot(xy[..., 0, None] - ex[:, 0], xy[..., 1, None] - ex[:, 1]) - ex[:, 2]   # [K, T, M]
            dist = np.minimum(dist, d_ex.min(axis=2))
        clearance = dist.min(axis=1) - obs.radius - self.safety_margin
        valid = clearance > 0.0

        if not valid.any():
            self._debug = {"stuck": True, "n_candidates": int(K), "n_valid": 0}
            return Action(0.0, 0.0)

        # 三项代价，各自归一化到 [0, 1]
        gx, gy = self.goal_for(obs)
        err = np.arctan2(gy - xy[:, -1, 1], gx - xy[:, -1, 0]) - th_end
        heading = np.abs(np.arctan2(np.sin(err), np.cos(err))) / math.pi
        clear_cost = 1.0 - np.minimum(clearance, self.clearance_cap) / self.clearance_cap
        vel_cost = (V_MAX - v) / V_MAX
        total = self.heading_gain * heading + self.clearance_gain * clear_cost + self.velocity_gain * vel_cost
        total = np.where(valid, total, np.inf)

        best = int(np.argmin(total))        # 并列时取下标最小的，保证确定性
        self._debug = {
            "stuck": False,
            "n_candidates": int(K),
            "n_valid": int(valid.sum()),
            "cost": float(total[best]),
            "cost_heading": float(heading[best]),
            "cost_clearance": float(clear_cost[best]),
            "cost_velocity": float(vel_cost[best]),
            "clearance": float(clearance[best]),
        }
        return Action(float(v[best]), float(w[best]))

    def debug(self) -> dict:
        return self._debug

    # ------------------------------------------------------------------ #
    # 给子类留的两个钩子（多车扩展用，见 nav.multi）。基础 DWA 不改变行为。
    # ------------------------------------------------------------------ #
    def goal_for(self, obs: Observation) -> tuple[float, float]:
        """朝向代价瞄准的点。默认是最终目标；路径跟踪时换成路径上的前视点。"""
        return obs.goal

    def extra_discs(self, obs: Observation):
        """额外的圆形禁入区，形状 [M, 3] 的 (x, y, 半径)，当成障碍处理。默认没有。"""
        return None
