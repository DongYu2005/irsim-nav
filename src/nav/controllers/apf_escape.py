"""带停滞逃逸的人工势场控制器（Issue #8）。

在基础 APF（``APFController``）之外增加一个确定性的停滞状态机：

- NORMAL：完全沿用基础 APF 的合力控制；
- 检测到在 ``stall_window`` 秒内净位移小于 ``stall_dist``、且 APF 输出接近停车时，
  进入 ESCAPE；
- ESCAPE 不追踪引力方向（U 形陷阱里引力正指向墙），改为沿最近障碍的切线绕行，
  并在切向上叠加少量离开墙面的法向分量；绕行手性在同一回合内锁定，避免左右横跳；
- 走出足够位移且 APF 合力恢复（不再抵消）后交回 NORMAL；超时则强制交回，
  若仍然停滞会在冷却后以同一手性再次进入 ESCAPE。

``use_escape=False``（默认）时 ``act`` 直接委托基础 APF，动作与基础版逐位一致，
用于 G0 对照；G2 只打开 ``use_escape``，其余参数与 ``apf_tuned.yaml`` 相同。

控制器只能读 ``obs``，不访问仿真器，也不使用随机数。
"""
from __future__ import annotations

import math
from collections import deque

import numpy as np

from nav.controllers.apf import APFController
from nav.types import Action, Observation, SceneInfo, W_MAX


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class APFEscapeController(APFController):
    """APF + 停滞检测与沿墙切线逃逸。name 为 ``apf_escape``。"""

    name = "apf_escape"

    def __init__(self, **params):
        escape_defaults = {
            # 消融开关：False 时与基础 APF 完全一致（G0）。
            "use_escape": False,
            # 停滞判据：时间窗 [s]、窗内净位移阈值 [m]、APF 线速度阈值 [m/s]。
            "stall_window": 3.0,
            "stall_dist": 0.20,
            "stall_v_eps": 0.15,
            # 逃逸运动。
            "escape_v": 0.5,          # 航向对准时的前进速度 [m/s]
            "escape_away": 0.5,       # 期望方向中离开墙面的法向分量权重
            "escape_clear_slow": 0.12,  # 净空低于该值时进一步减速 [m]
            "normal_filter_alpha": 0.3,  # 最近墙法向低通系数，抑制墙角跳变
            # 状态机计时与恢复条件。
            "escape_min_time": 3.0,   # 进入后至少保持的时间 [s]
            "escape_max_time": 30.0,  # 单次逃逸最长时间，超时强制交回 [s]
            "escape_progress": 1.0,   # 逃逸累计里程达到该值后才允许恢复退出 [m]
            "escape_heading_tol": 0.8,  # 恢复时要求航向与合力方向接近 [rad]
            "escape_cooldown": 1.0,   # 退出后再次触发的冷却时间 [s]
        }
        escape_defaults.update(params)
        super().__init__(**escape_defaults)
        self._reset_escape_state()

    def _reset_escape_state(self) -> None:
        # (t, x, y) 滑动位置窗。
        self._hist: deque[tuple[float, float, float]] = deque()
        self._mode = 0                 # 0=NORMAL, 1=ESCAPE
        self._side = 0                # 锁定的绕行手性：+1 / -1，0=尚未选择
        self._esc_start_t = 0.0
        self._esc_start_xy: np.ndarray | None = None
        self._esc_exit_reason = ""
        self._last_end_t = -1.0e9
        self._last_window_disp = math.inf
        self._normal_filt: np.ndarray | None = None
        self._travel = 0.0
        self._last_xy: np.ndarray | None = None

    def reset(self, scene: SceneInfo, robot_id: int) -> None:
        super().reset(scene, robot_id)
        self._reset_escape_state()

    # ------------------------------------------------------------------ #
    # 几何辅助
    # ------------------------------------------------------------------ #
    def _nearest_wall_normal(self, obs: Observation, position: np.ndarray,
                            filtered: bool = False) -> np.ndarray:
        """返回最近障碍点指向车心的单位法向；没有障碍时返回 +x。

        filtered=True 时对法向做指数平滑，避免在两面墙的最近点之间跳变。
        """
        points, distances = obs.obstacles.nearest_points_all(position)
        normal = np.array([1.0, 0.0])
        if len(distances) > 0:
            i = int(np.argmin(np.asarray(distances)))
            raw = position - np.asarray(points[i], dtype=float)
            norm = float(np.linalg.norm(raw))
            if norm > 1e-9:
                normal = raw / norm
        if not filtered:
            return normal
        alpha = self.params["normal_filter_alpha"]
        if self._normal_filt is None:
            self._normal_filt = normal
        else:
            blended = alpha * normal + (1.0 - alpha) * self._normal_filt
            norm = float(np.linalg.norm(blended))
            self._normal_filt = blended / norm if norm > 1e-9 else normal
        return self._normal_filt

    def _choose_side(self, obs: Observation, position: np.ndarray, theta: float,
                     normal: np.ndarray) -> int:
        """确定性选择切线方向：优先顺着当前车头；正对墙时参考目标的切向投影。"""
        tangent_left = np.array([-normal[1], normal[0]])  # 法向逆时针转 90°
        heading = np.array([math.cos(theta), math.sin(theta)])
        align = float(np.dot(tangent_left, heading))
        if abs(align) >= 0.2:
            return 1 if align >= 0.0 else -1

        goal_vec = np.asarray(obs.goal, dtype=float) - position
        goal_norm = float(np.linalg.norm(goal_vec))
        if goal_norm > 1e-9:
            goal_dir = goal_vec / goal_norm
            proj = float(np.dot(tangent_left, goal_dir))
            if abs(proj) >= 0.1:
                return 1 if proj >= 0.0 else -1
        # 完全对称时固定选左侧，保证可复现。
        return 1

    # ------------------------------------------------------------------ #
    # 状态切换
    # ------------------------------------------------------------------ #
    def _window_displacement(self, t: float, position: np.ndarray) -> float:
        self._hist.append((t, float(position[0]), float(position[1])))
        window = self.params["stall_window"]
        while len(self._hist) > 2 and t - self._hist[0][0] > window:
            self._hist.popleft()
        if len(self._hist) < 2:
            return math.inf
        x0, y0 = self._hist[0][1], self._hist[0][2]
        return float(np.hypot(position[0] - x0, position[1] - y0))

    def _enter_escape(self, obs: Observation, position: np.ndarray, t: float) -> None:
        normal = self._nearest_wall_normal(obs, position)
        self._normal_filt = normal.copy()
        # 同一回合内锁定手性；第一次才按几何选择。
        if self._side == 0:
            self._side = self._choose_side(obs, position, obs.pose.theta, normal)
        self._mode = 1
        self._esc_start_t = t
        self._esc_start_xy = position.copy()
        self._last_xy = position.copy()
        self._travel = 0.0
        self._esc_exit_reason = ""

    def _escape_command(self, obs: Observation, position: np.ndarray,
                        theta: float) -> Action:
        """沿锁定切线 + 离墙法向行驶，航向控制与基础 APF 保持同一套增益。"""
        normal = self._nearest_wall_normal(obs, position, filtered=True)
        tangent_left = np.array([-normal[1], normal[0]])
        tangent = self._side * tangent_left
        desired_vec = tangent + self.params["escape_away"] * normal
        desired_norm = float(np.linalg.norm(desired_vec))
        if desired_norm < 1e-9:
            desired_theta = theta
        else:
            desired_theta = math.atan2(desired_vec[1], desired_vec[0])

        heading_error = _wrap_angle(desired_theta - theta)
        w = float(np.clip(self.params["k_w"] * heading_error, -W_MAX, W_MAX))
        v = self.params["escape_v"] * max(math.cos(heading_error), 0.0)

        clearance = self._last_debug.get("min_clearance", math.inf)
        if math.isfinite(clearance) and clearance < self.params["escape_clear_slow"]:
            v *= 0.3
        return Action(v=float(v), w=w)

    def _should_exit(self, t: float) -> str:
        elapsed = t - self._esc_start_t
        if elapsed < self.params["escape_min_time"]:
            return ""
        if elapsed >= self.params["escape_max_time"]:
            return "max_time"

        force_norm = self._last_debug.get("F_norm", 0.0)
        heading_error = abs(self._last_debug.get("heading_error", math.pi))
        # 已沿墙行驶足够里程，且 APF 合力不再抵消、车头对准合力方向时才交回。
        if (self._travel >= self.params["escape_progress"]
                and force_norm > 2.0 * self.params["F_eps"]
                and heading_error < self.params["escape_heading_tol"]):
            return "force_recovered"
        return ""

    # ------------------------------------------------------------------ #
    # 主入口
    # ------------------------------------------------------------------ #
    def act(self, obs: Observation) -> Action:
        position = np.array([obs.pose.x, obs.pose.y], dtype=float)
        t = float(obs.t)

        # G0：关闭逃逸，直接走基础 APF，不维护任何会影响动作的状态。
        if not self.params["use_escape"]:
            action = super().act(obs)
            self._last_debug["escape_mode"] = 0
            self._last_debug["escape_side"] = 0
            return action

        displacement = self._window_displacement(t, position)
        self._last_window_disp = displacement

        if self._mode == 0:
            # 先让 APF 计算动作与 F_att/F_rep/F_norm 等调试量。
            action = super().act(obs)
            window_ready = (
                len(self._hist) >= 2
                and t - self._hist[0][0] >= 0.9 * self.params["stall_window"]
            )
            cooled = t - self._last_end_t >= self.params["escape_cooldown"]
            stalled = (
                window_ready
                and displacement < self.params["stall_dist"]
                and action.v <= self.params["stall_v_eps"]
            )
            if cooled and stalled:
                self._enter_escape(obs, position, t)
                action = self._escape_command(obs, position, obs.pose.theta)
        else:
            # 逃逸期间仍调用一次 APF，用于恢复判据和力场调试记录。
            super().act(obs)
            if self._last_xy is not None:
                self._travel += float(np.linalg.norm(position - self._last_xy))
            self._last_xy = position.copy()
            action = self._escape_command(obs, position, obs.pose.theta)
            reason = self._should_exit(t)
            if reason:
                self._esc_exit_reason = reason
                self._mode = 0
                self._last_end_t = t

        self._last_debug.update({
            "escape_mode": self._mode,
            "escape_side": self._side if self._mode == 1 else 0,
            "stall_disp": round(self._last_window_disp, 4)
            if math.isfinite(self._last_window_disp) else None,
            "escape_t": round(t - self._esc_start_t, 2) if self._mode == 1 else 0.0,
        })
        return action
