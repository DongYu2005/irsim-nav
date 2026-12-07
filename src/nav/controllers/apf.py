"""人工势场法（APF）基础控制器。"""
from __future__ import annotations

import math

import numpy as np

from nav.controllers.base import Controller
from nav.types import Action, Observation, SceneInfo, V_MAX, V_MIN, W_MAX


class APFController(Controller):
    """人工势场法控制器。

    需求说明
    ========

    1. 吸引力（指向目标）
       设车的位置 q、目标 q_g，d_g = ‖q_g − q‖。
       建议用"近处二次、远处线性"的形式，避免离目标很远时吸引力过大：

           F_att = k_att · (q_g − q)                     当 d_g ≤ d_switch
           F_att = k_att · d_switch · (q_g − q) / d_g    当 d_g > d_switch

    2. 斥力（背离障碍）
       对影响范围 d0 内的每个障碍 i，设 ρ_i 为**车体表面**到障碍表面的距离
       （= 车心到障碍的距离 − 车半径），n_i 为从障碍最近点指向车心的单位向量：

           F_rep,i = k_rep · (1/ρ_i − 1/d0) · (1/ρ_i²) · n_i     当 0 < ρ_i ≤ d0
           F_rep,i = 0                                           当 ρ_i > d0

       每个障碍的最近点和距离用 `obs.obstacles.nearest_points_all(p)` 一次拿到
       （返回坐标 [M, 2] 和距离 [M]，顺序与 `obs.obstacles.shapes` 一致；只要全局最近的
       一个就用 `nearest_points(p)`）。边界墙也在里面，`shapes[i]["boundary"]` 为 True，
       可以考虑对它用更小的 d0。ρ_i 很小时要做下限保护，避免除以 0。
       多车场景里 `obs.neighbors` 中的其他车当成半径为 `nb.radius` 的圆形障碍处理。

    3. 合力 → (v, ω)
       F = F_att + Σ F_rep,i，期望朝向 θ_d = atan2(F_y, F_x)，航向误差 e = wrap(θ_d − θ)。

           ω = clip(k_w · e, −1.5, 1.5)
           v = clip(k_v · ‖F‖, 0, 1) · max(cos e, 0)      # 朝向没对准时减速，不倒车

       输出必须满足 0 ≤ v ≤ 1 m/s、|ω| ≤ 1.5 rad/s（底座会再裁剪一次并计入 n_clipped，
       但控制器自己应当保证不超限）。

    4. 可调参数（全部经构造函数传入，默认值写在 configs/methods/apf_default.yaml）
       - k_att     吸引力增益
       - k_rep     斥力增益
       - d0        斥力影响范围 [m]
       - d_switch  吸引力从二次切换到线性的距离 [m]
       - k_v, k_w  合力到线速度、航向误差到角速度的增益
       上面的公式和参数名是建议，可以调整，但要在 docstring 和 apf_default.yaml 里同步写清楚。
       调参只能用 split=tune 的场景，结果提交为 configs/methods/apf_tuned.yaml。

    5. 局部最小值
       基础版**不处理**局部最小值（合力为零或来回振荡，例如 U 形障碍里）。基础版在这种
       场景下超时是预期行为，要如实记录。脱困由后续的改进项处理，改进版另起一个类
       （例如 `APFEscapeController`，name="apf_escape"），并在 registry.py 里注册，
       保证改进前后能在同一批场景上对照。

    6. 接口要求（见 docs/interface.md）
       - `act()` 必须是确定性的，只能读 `obs`，不能访问 IR-SIM 的 env；
       - `debug()` 建议返回每步的 ‖F_att‖、‖F_rep‖、最近障碍距离，便于分析失败原因；
       - 验收：`pytest tests/test_apf.py` 通过（三个单车样例场景都能跑完、不报错、
         动作都在约束范围内）。
    """

    name = "apf"

    def __init__(self, **params):
        # 与 apf_default.yaml 保持一致，确保直接实例化时也有完整参数。
        defaults = {
            "k_att": 1.0,
            "k_rep": 0.5,
            "d0": 1.5,
            "d_switch": 2.0,
            "k_v": 1.0,
            "k_w": 2.0,
            "F_eps": 0.05,
            "rho_min": 0.05,
        }
        defaults.update(params)
        super().__init__(**defaults)
        self._last_debug: dict[str, float] = {}

    def reset(self, scene: SceneInfo, robot_id: int) -> None:
        # 基础版没有逃逸状态，每个回合只需清空上一回合的调试缓存。
        self._last_debug = {}

    def _attractive_force(self, position: np.ndarray, goal: np.ndarray) -> np.ndarray:
        delta = goal - position
        distance = float(np.linalg.norm(delta))
        if distance == 0.0:
            return np.zeros(2)
        k_att = self.params["k_att"]
        d_switch = self.params["d_switch"]
        # 近处引力随距离增长；远处固定引力模长，避免目标很远时速度过度饱和。
        scale = k_att if distance <= d_switch else k_att * d_switch / distance
        return scale * delta

    def _single_repulsion(self, clearance: float, direction: np.ndarray) -> np.ndarray:
        d0 = self.params["d0"]
        # 只对 d0 范围内的障碍施加斥力，范围外保持为零。
        if clearance <= 0.0 or clearance > d0:
            return np.zeros(2)
        # 距离下限只用于避免除零，不改变障碍是否进入影响范围的判断。
        rho = max(clearance, self.params["rho_min"])
        magnitude = self.params["k_rep"] * (1.0 / rho - 1.0 / d0) / (rho * rho)
        return magnitude * direction

    def _repulsive_force(self, obs: Observation, position: np.ndarray) -> tuple[np.ndarray, float]:
        total = np.zeros(2)
        min_clearance = math.inf
        nearest_points, distances = obs.obstacles.nearest_points_all(position)
        for point, distance in zip(nearest_points, distances):
            # geometry 返回车心到障碍表面的距离，还要减去本车半径。
            clearance = float(distance) - obs.radius
            min_clearance = min(min_clearance, clearance)
            if clearance <= 0.0 or clearance > self.params["d0"]:
                continue
            offset = position - point
            total += self._single_repulsion(clearance, offset / np.linalg.norm(offset))

        for neighbor in obs.neighbors:
            # 邻居视为圆形障碍，两个车体圆之间的间隙要扣除双方半径。
            offset = position - np.array([neighbor.pose.x, neighbor.pose.y])
            center_distance = float(np.linalg.norm(offset))
            clearance = center_distance - obs.radius - neighbor.radius
            min_clearance = min(min_clearance, clearance)
            if clearance <= 0.0 or clearance > self.params["d0"]:
                continue
            total += self._single_repulsion(clearance, offset / center_distance)
        return total, min_clearance

    def _action_from_force(self, force: np.ndarray, theta: float) -> tuple[Action, float]:
        force_norm = float(np.linalg.norm(force))
        # 合力接近零时没有可靠的期望朝向，直接停车，避免 atan2(0, 0)。
        if force_norm < self.params["F_eps"]:
            return Action(v=0.0, w=0.0), 0.0
        desired_theta = math.atan2(force[1], force[0])
        # 用 atan2(sin, cos) 把航向误差环绕到 [-pi, pi]，避免跨越 ±pi 时多转一圈。
        heading_error = math.atan2(math.sin(desired_theta - theta), math.cos(desired_theta - theta))
        w = min(max(self.params["k_w"] * heading_error, -W_MAX), W_MAX)
        # 合力指向车侧或车后时减速；cos(e)<=0 时只转向，不倒车。
        v = min(max(self.params["k_v"] * force_norm, V_MIN), V_MAX) * max(math.cos(heading_error), 0.0)
        return Action(v=float(v), w=float(w)), heading_error

    def act(self, obs: Observation) -> Action:
        position = np.array([obs.pose.x, obs.pose.y], dtype=float)
        goal = np.asarray(obs.goal, dtype=float)
        attractive = self._attractive_force(position, goal)
        repulsive, min_clearance = self._repulsive_force(obs, position)
        force = attractive + repulsive
        action, heading_error = self._action_from_force(force, obs.pose.theta)
        # debug() 不接收 obs，因此缓存最近一次计算的标量结果。
        self._last_debug = {
            "F_att": float(np.linalg.norm(attractive)),
            "F_rep": float(np.linalg.norm(repulsive)),
            "F_norm": float(np.linalg.norm(force)),
            "min_clearance": min_clearance,
            "heading_error": heading_error,
        }
        return action

    def debug(self) -> dict[str, float]:
        return self._last_debug.copy()
