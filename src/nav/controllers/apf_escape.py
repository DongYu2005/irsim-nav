"""带确定性逃逸、GNRON 门控和窄通道自适应的 APF 控制器。"""
from __future__ import annotations

import math
from collections import deque

import numpy as np

from nav.controllers.apf import APFController
from nav.controllers.apf_opening import PortalTarget, find_portal, ray_distance
from nav.types import Action, Observation, SceneInfo


class APFEscapeController(APFController):
    """在独立开关下扩展基础 APF，全关时沿用原始动作链路。"""

    name = "apf_escape"

    def __init__(self, **params):
        defaults = {
            "use_escape": False,
            "use_gnron": False,
            "use_narrow": False,
            "W": 20,
            "displacement_th": 0.10,
            "progress_th": 0.05,
            "N_stuck": 10,
            "oscillation_flips": 6,
            "L": 1.5,
            "alpha": 1.0,
            "beta": 0.5,
            "probe_angle_weight": 0.5,
            "T_hold": 20,
            "T_escape_max": 100,
            "T_recover": 20,
            "recover_steps": 10,
            "recover_min_steps_down": 8,
            "escape_clearance": 0.10,
            "line_of_sight_samples": 20,
            "n": 2.0,
            "d_safe": 1.0,
            "gnron_safe_clearance": 0.15,
            "kappa": 0.8,
            "v_narrow": 0.4,
            "narrow_enter": 1.5,
            "narrow_exit": 2.0,
            "narrow_hold": 10,
            "narrow_side_angle": 30.0,
            "narrow_max_side_distance": 1.5,
            "narrow_margin": 0.10,
            "narrow_side_gain": 0.20,
            "narrow_safe_clearance": 0.15,
            "portal_detect_range": 3.0,
            "portal_width_min": 0.65,
            "portal_width_max": 1.5,
            "portal_wall_min_span": 3.0,
            "portal_wall_angle": 10.0,
            "portal_line_tol": 0.10,
            "portal_jamb_tol": 0.25,
            "portal_pre_distance": 0.8,
            "portal_post_distance": 0.8,
            "portal_goal_tolerance": 0.25,
            "portal_clearance": 0.10,
            "portal_goal_weight": 0.5,
            "portal_samples": 21,
            "T_portal_max": 200,
            "portal_cooldown": 50,
        }
        defaults.update(params)
        super().__init__(**defaults)
        self._clear_state()

    def _clear_state(self) -> None:
        window = int(self.params["W"])
        self._positions = deque(maxlen=window + 1)
        self._goal_distances = deque(maxlen=max(window + 1, int(self.params["recover_steps"]) + 1))
        self._heading_errors = deque(maxlen=window)
        self._mode = "NORMAL"
        self._escape_side = 0
        self._escape_tangent = np.zeros(2)
        self._escape_steps = 0
        self._escape_attempts = 0
        self._recover_step = 0
        self._stuck_streak = 0
        self._last_stuck = False
        self._escape_count = 0
        self._stuck_count = 0
        self._mode_switches = 0
        self._narrow_active = False
        self._narrow_steps = 0
        self._narrow_width = math.inf
        self._narrow_d0 = float(self.params["d0"])
        self._narrow_blocked = False
        self._narrow_sides: list[int] = []
        self._portal: PortalTarget | None = None
        self._portal_state = "IDLE"
        self._portal_steps = 0
        self._portal_cooldown = 0
        self._portal_count = 0
        self._portal_crossings = 0
        self._portal_reject_reason = ""
        self._portal_positions = deque(maxlen=window + 1)
        self._portal_stuck_streak = 0
        self._portal_attempts = {}
        self._portal_locked_keys = set()
        self._portal_current_attempt = 0
        self._portal_last_attempt = 0
        self._portal_locked = False
        self._portal_lock_count = 0
        self._target_source = "goal"

    def reset(self, scene: SceneInfo, robot_id: int) -> None:
        super().reset(scene, robot_id)
        self._clear_state()

    def _set_mode(self, mode: str) -> None:
        if mode != self._mode:
            self._mode = mode
            self._mode_switches += 1

    def _side_tangent(self, position: np.ndarray, obs: Observation, side: int) -> np.ndarray:
        if len(obs.obstacles):
            point, _ = obs.obstacles.nearest_points(position)
            normal = position - point
            norm = float(np.linalg.norm(normal))
        else:
            normal = np.zeros(2)
            norm = 0.0
        if norm <= 1e-12:
            normal = np.array([math.cos(obs.pose.theta), math.sin(obs.pose.theta)])
        else:
            normal = normal / norm
        # 左侧固定为法向逆时针旋转 90 度，右侧反之。
        return np.array([-normal[1], normal[0]]) if side > 0 else np.array([normal[1], -normal[0]])

    def _choose_escape_side(self, position: np.ndarray, goal: np.ndarray, obs: Observation) -> int:
        goal_delta = goal - position
        goal_distance = float(np.linalg.norm(goal_delta))
        goal_direction = goal_delta / goal_distance if goal_distance > 1e-12 else np.array([1.0, 0.0])
        length = float(self.params["L"])
        scores = {}
        for side in (1, -1):
            tangent = self._side_tangent(position, obs, side)
            probe = position + length * tangent
            clearance = float(obs.obstacles.distance(probe)[0]) - obs.radius
            angle = math.acos(float(np.clip(np.dot(tangent, goal_direction), -1.0, 1.0)))
            # 净空越大、偏离目标越小越优；分数完全相等时固定选左。
            scores[side] = clearance - float(self.params["probe_angle_weight"]) * angle
        return 1 if scores[1] >= scores[-1] else -1

    def _virtual_target(
        self,
        position: np.ndarray,
        goal: np.ndarray,
        obs: Observation,
        tangent: np.ndarray,
        alpha: float,
    ) -> np.ndarray:
        goal_delta = goal - position
        goal_distance = float(np.linalg.norm(goal_delta))
        goal_direction = goal_delta / goal_distance if goal_distance > 1e-12 else np.zeros(2)
        direction = alpha * tangent + float(self.params["beta"]) * goal_direction
        norm = float(np.linalg.norm(direction))
        if norm <= 1e-12:
            direction = tangent
            norm = 1.0
        direction = direction / norm
        xmin, ymin, xmax, ymax = obs.obstacles.bounds
        margin = obs.radius
        best = position.copy()
        best_clearance = -math.inf
        # 虚拟目标先缩放到场地内，再按固定比例缩短，避免落入障碍。
        for scale in (1.0, 0.75, 0.5, 0.25):
            candidate = position + float(self.params["L"]) * scale * direction
            candidate = np.array([
                np.clip(candidate[0], xmin + margin, xmax - margin),
                np.clip(candidate[1], ymin + margin, ymax - margin),
            ])
            clearance = float(obs.obstacles.distance(candidate)[0]) - obs.radius
            if clearance > float(self.params["escape_clearance"]):
                return candidate
            if clearance > best_clearance:
                best = candidate
                best_clearance = clearance
        return best

    def _start_escape(self, position: np.ndarray, goal: np.ndarray, obs: Observation) -> None:
        self._escape_side = self._choose_escape_side(position, goal, obs)
        self._escape_tangent = self._side_tangent(position, obs, self._escape_side)
        self._escape_steps = 1
        self._escape_attempts = 0
        self._recover_step = 0
        self._stuck_streak = 0
        self._stuck_count += 1
        self._escape_count += 1
        self._positions.clear()
        self._goal_distances.clear()
        self._heading_errors.clear()
        self._set_mode("ESCAPE_LEFT" if self._escape_side > 0 else "ESCAPE_RIGHT")

    def _detect_stuck(self, obs: Observation, position: np.ndarray, goal: np.ndarray, force_norm: float, heading_error: float) -> bool:
        window = int(self.params["W"])
        self._last_stuck = False
        if len(self._positions) < window:
            self._stuck_streak = 0
            return False
        displacement = float(np.linalg.norm(position - self._positions[0]))
        goal_distance = float(np.linalg.norm(goal - position))
        progress = self._goal_distances[0] - goal_distance
        signs = [1 if e > 0.0 else -1 if e < 0.0 else 0 for e in (*self._heading_errors, heading_error)]
        signs = [s for s in signs[-window:] if s]
        flips = sum(a != b for a, b in zip(signs, signs[1:]))
        low_progress = displacement < self.params["displacement_th"] and progress < self.params["progress_th"]
        zero_lock = force_norm < self.params["F_eps"] and abs(obs.velocity[0]) < 0.05
        oscillation = displacement < self.params["displacement_th"] and flips > self.params["oscillation_flips"]
        self._last_stuck = bool(low_progress or zero_lock or oscillation)
        self._stuck_streak = self._stuck_streak + 1 if self._last_stuck else 0
        return self._stuck_streak >= int(self.params["N_stuck"])

    def _line_of_sight_clear(self, position: np.ndarray, goal: np.ndarray, obs: Observation) -> bool:
        count = int(self.params["line_of_sight_samples"])
        points = np.linspace(position, goal, count + 1)[1:]
        clearances = obs.obstacles.distance(points) - obs.radius
        return bool(np.all(clearances > self.params["escape_clearance"]))

    def _goal_progressing(self, goal_distance: float) -> bool:
        count = int(self.params["recover_steps"])
        values = list(self._goal_distances)[-count:] + [goal_distance]
        if len(values) != count + 1:
            return False
        differences = np.diff(np.asarray(values))
        total_progress = values[0] - values[-1]
        down_steps = int(np.sum(differences < 0.0))
        return bool(
            total_progress >= self.params["progress_th"]
            and down_steps >= int(self.params["recover_min_steps_down"])
        )

    def _update_escape_mode(self, obs: Observation, position: np.ndarray, goal: np.ndarray, force_norm: float, heading_error: float) -> None:
        goal_distance = float(np.linalg.norm(goal - position))
        if self._mode == "NORMAL":
            if self._detect_stuck(obs, position, goal, force_norm, heading_error):
                self._start_escape(position, goal, obs)
            return

        self._last_stuck = False
        if self._mode == "RECOVER":
            self._recover_step += 1
            if self._recover_step >= int(self.params["T_recover"]):
                self._set_mode("NORMAL")
                self._escape_side = 0
                self._escape_steps = 0
                self._escape_attempts = 0
                self._recover_step = 0
                self._positions.clear()
                self._goal_distances.clear()
                self._heading_errors.clear()
            return

        self._escape_steps += 1
        if self._escape_steps > int(self.params["T_escape_max"]):
            if self._escape_attempts == 0:
                # 首次到达上限固定换边；第二次到达上限后退出逃逸。
                self._escape_attempts = 1
                self._escape_side = -self._escape_side
                self._escape_tangent = self._side_tangent(position, obs, self._escape_side)
                self._escape_steps = 1
                self._escape_count += 1
                self._set_mode("ESCAPE_LEFT" if self._escape_side > 0 else "ESCAPE_RIGHT")
            else:
                self._set_mode("RECOVER")
                self._recover_step = 0
            return
        if self._escape_steps >= int(self.params["T_hold"]):
            if self._line_of_sight_clear(position, goal, obs) and self._goal_progressing(goal_distance):
                self._set_mode("RECOVER")
                self._recover_step = 0

    def _release_portal(self, cooldown: int = 0, reason: str = "") -> None:
        self._portal = None
        self._portal_state = "IDLE"
        self._portal_steps = 0
        self._portal_cooldown = cooldown
        self._portal_reject_reason = reason
        self._portal_positions.clear()
        self._portal_stuck_streak = 0
        self._target_source = "goal"

    def _update_portal(self, obs: Observation, position: np.ndarray, goal: np.ndarray) -> None:
        if not self.params["use_narrow"] or self._portal_state == "BLOCKED":
            return
        if self._portal_state in {"APPROACH", "CROSS"} and self._portal is not None:
            self._portal_steps += 1
            self._portal_positions.append(position.copy())
            if len(self._portal_positions) > int(self.params["W"]):
                displacement = float(np.linalg.norm(position - self._portal_positions[0]))
                self._portal_stuck_streak = self._portal_stuck_streak + 1 if displacement < self.params["displacement_th"] else 0
            if self._portal_steps > int(self.params["T_portal_max"]) or self._portal_stuck_streak >= int(self.params["N_stuck"]):
                # 同一门洞第二次失败后锁定，避免冷却结束无限重复捕获。
                key = self._portal.key
                self._portal_last_attempt = self._portal_current_attempt
                self._portal_locked = self._portal_current_attempt >= 2
                if self._portal_locked and key not in self._portal_locked_keys:
                    self._portal_locked_keys.add(key)
                    self._portal_lock_count += 1
                self._release_portal(int(self.params["portal_cooldown"]), "no_progress")
                return
            if self._portal_state == "APPROACH":
                if float(np.linalg.norm(position - self._portal.pre)) <= self.params["portal_goal_tolerance"]:
                    self._portal_state = "CROSS"
                    self._portal_positions.clear()
                    self._portal_stuck_streak = 0
            elif float(np.linalg.norm(position - self._portal.post)) <= 0.30:
                self._portal_crossings += 1
                self._release_portal()
            return
        if self._portal_cooldown > 0:
            self._portal_cooldown -= 1
            return
        # A 已开始逃逸时不抢占；只有 NORMAL 才允许 C 获取门洞目标。
        if self.params["use_escape"] and self._mode != "NORMAL":
            return
        portal = find_portal(obs, position, goal, self.params, self._portal_locked_keys)
        if portal is not None:
            self._portal = portal
            self._portal_state = "APPROACH"
            self._portal_steps = 0
            self._portal_count += 1
            self._portal_attempts[portal.key] = self._portal_attempts.get(portal.key, 0) + 1
            self._portal_current_attempt = self._portal_attempts[portal.key]
            self._portal_last_attempt = self._portal_current_attempt
            self._portal_locked = False
            self._portal_reject_reason = ""
            self._portal_positions.clear()
            self._portal_stuck_streak = 0

    def _update_narrow(self, obs: Observation, position: np.ndarray, points: np.ndarray, distances: np.ndarray) -> None:
        self._narrow_sides = [0] * len(points)
        self._narrow_d0 = float(self.params["d0"])
        self._narrow_width = math.inf
        self._narrow_blocked = False
        if not self.params["use_narrow"]:
            self._narrow_active = False
            self._narrow_steps = 0
            return

        heading = np.array([math.cos(obs.pose.theta), math.sin(obs.pose.theta)])
        left = np.array([-heading[1], heading[0]])
        portal_frame = self._portal_state in {"APPROACH", "CROSS"} and self._portal is not None
        if portal_frame:
            # 接近和穿越都使用墙体坐标系，避免车头未对正时误估方向。
            heading = -self._portal.normal
            left = self._portal.tangent
        lateral_limit = math.sin(math.radians(float(self.params["narrow_side_angle"])))
        side_distances = {1: math.inf, -1: math.inf}
        for i, (point, distance) in enumerate(zip(points, distances)):
            offset = point - position
            norm = float(np.linalg.norm(offset))
            if norm <= 1e-12:
                continue
            direction = offset / norm
            if portal_frame:
                relative = point - self._portal.center
                along = float(np.dot(relative, self._portal.tangent))
                across = abs(float(np.dot(relative, self._portal.normal)))
                if across <= max(0.4, 2.0 * obs.radius) and abs(along) >= self._portal.width / 2.0 - 0.05:
                    side = 1 if along > 0.0 else -1
                    self._narrow_sides[i] = side
                    continue
            # 只把靠近车头左右轴的障碍视为侧墙，正前方障碍不缩减斥力。
            if abs(float(np.dot(direction, heading))) > lateral_limit:
                continue
            side = 1 if float(np.dot(direction, left)) > 0.0 else -1
            self._narrow_sides[i] = side
            side_distances[side] = min(side_distances[side], float(distance))

        if portal_frame:
            max_distance = float(self.params["narrow_max_side_distance"])
            measured = {
                1: ray_distance(obs, position, self._portal.tangent, max_distance),
                -1: ray_distance(obs, position, -self._portal.tangent, max_distance),
            }
            if all(np.isfinite(d) for d in measured.values()):
                side_distances = measured
            else:
                # 入口外射线尚未碰到两侧门柱时，使用已验证门洞的固定宽度。
                side_distances = {1: self._portal.width / 2.0, -1: self._portal.width / 2.0}
        reliable = all(d <= self.params["narrow_max_side_distance"] for d in side_distances.values())
        if reliable:
            self._narrow_width = side_distances[1] + side_distances[-1]
        passable = reliable and self._narrow_width > 2.0 * (obs.radius + float(self.params["narrow_margin"]))
        if self._portal_state == "CROSS" and reliable and not passable:
            self._portal_state = "BLOCKED"

        if not self._narrow_active:
            if reliable and self._narrow_width < self.params["narrow_enter"]:
                self._narrow_active = True
                self._narrow_steps = 0
        else:
            self._narrow_steps += 1
            if self._narrow_steps >= int(self.params["narrow_hold"]):
                if not reliable or self._narrow_width > self.params["narrow_exit"]:
                    self._narrow_active = False
                    self._narrow_steps = 0

        if self._narrow_active:
            if reliable and passable:
                # 侧墙影响范围随通道半宽缩小，并保留 rho_min 数值保护。
                self._narrow_d0 = min(float(self.params["d0"]), float(self.params["kappa"]) * self._narrow_width / 2.0)
            self._narrow_blocked = reliable and not passable
        else:
            self._narrow_width = self._narrow_width if reliable else math.inf

    def _modified_repulsion(
        self,
        obs: Observation,
        position: np.ndarray,
        goal_distance: float,
        points: np.ndarray,
        distances: np.ndarray,
    ) -> tuple[np.ndarray, float]:
        total = np.zeros(2)
        min_clearance = math.inf
        base_d0 = float(self.params["d0"])
        gate = min(1.0, (goal_distance / float(self.params["d_safe"])) ** float(self.params["n"]))

        def single(clearance: float, direction: np.ndarray, d0: float, side_wall: bool = False) -> np.ndarray:
            if clearance <= 0.0 or clearance > d0:
                return np.zeros(2)
            rho = max(clearance, self.params["rho_min"])
            magnitude = self.params["k_rep"] * (1.0 / rho - 1.0 / d0) / (rho * rho)
            force = magnitude * direction
            if side_wall and clearance > self.params["narrow_safe_clearance"]:
                # 仅降低已识别侧墙的斥力；贴近障碍时恢复完整保护。
                force = float(self.params["narrow_side_gain"]) * force
            # GNRON 只衰减斥力；贴近障碍时恢复完整斥力，保留安全保护。
            if self.params["use_gnron"] and clearance > self.params["gnron_safe_clearance"]:
                force = gate * force
            return force

        for i, (point, distance) in enumerate(zip(points, distances)):
            clearance = float(distance) - obs.radius
            min_clearance = min(min_clearance, clearance)
            if clearance <= 0.0:
                continue
            offset = position - point
            norm = float(np.linalg.norm(offset))
            if norm <= 1e-12:
                continue
            side_wall = bool(self._narrow_active and self._narrow_sides[i])
            d0 = self._narrow_d0 if side_wall else base_d0
            total += single(clearance, offset / norm, d0, side_wall)

        for neighbor in obs.neighbors:
            offset = position - np.array([neighbor.pose.x, neighbor.pose.y])
            center_distance = float(np.linalg.norm(offset))
            clearance = center_distance - obs.radius - neighbor.radius
            min_clearance = min(min_clearance, clearance)
            if clearance <= 0.0 or center_distance <= 1e-12:
                continue
            total += single(clearance, offset / center_distance, base_d0)
        return total, min_clearance

    def act(self, obs: Observation) -> Action:
        if not (self.params["use_escape"] or self.params["use_gnron"] or self.params["use_narrow"]):
            return super().act(obs)

        position = np.array([obs.pose.x, obs.pose.y], dtype=float)
        goal = np.asarray(obs.goal, dtype=float)
        self._update_portal(obs, position, goal)
        points, distances = obs.obstacles.nearest_points_all(position)
        self._update_narrow(obs, position, points, distances)
        goal_distance = float(np.linalg.norm(goal - position))
        repulsive, min_clearance = self._modified_repulsion(obs, position, goal_distance, points, distances)
        attractive = self._attractive_force(position, goal)
        force = attractive + repulsive
        preliminary_action, heading_error = self._action_from_force(force, obs.pose.theta)
        del preliminary_action

        portal_owns_target = self._portal_state in {"APPROACH", "CROSS"} and self._portal is not None
        if self.params["use_escape"]:
            if portal_owns_target or self._portal_state == "BLOCKED":
                # C 持有有效门洞时暂停 A，避免生成第二个虚拟目标。
                self._stuck_streak = 0
                self._last_stuck = False
            else:
                self._update_escape_mode(obs, position, goal, float(np.linalg.norm(force)), heading_error)

        self._target_source = "goal"
        if portal_owns_target and self._portal is not None:
            target = self._portal.pre if self._portal_state == "APPROACH" else self._portal.post
            attractive = self._attractive_force(position, target)
            force = attractive + repulsive
            self._target_source = "narrow"
        elif self.params["use_escape"] and self._mode != "NORMAL":
            if len(obs.obstacles):
                # 左右侧保持锁定，切向随最近法向更新，使逃逸能够沿墙转向。
                self._escape_tangent = self._side_tangent(position, obs, self._escape_side)
            tangent = self._escape_tangent
            alpha = float(self.params["alpha"])
            if self._mode == "RECOVER":
                # 恢复期逐步减少绕行权重，避免虚拟目标瞬间跳回真目标。
                alpha *= max(0.0, 1.0 - self._recover_step / float(self.params["T_recover"]))
            target = self._virtual_target(position, goal, obs, tangent, alpha)
            attractive = self._attractive_force(position, target)
            force = attractive + repulsive
            self._target_source = "escape"

        action, heading_error = self._action_from_force(force, obs.pose.theta)
        if self._narrow_active and self._portal_state != "APPROACH":
            action = Action(v=min(action.v, float(self.params["v_narrow"])), w=action.w)
        if self._narrow_blocked:
            action = Action(v=0.0, w=action.w)
        if self._portal_state == "BLOCKED":
            self._narrow_blocked = True
            action = Action(v=0.0, w=0.0)

        if self.params["use_escape"]:
            self._positions.append(position.copy())
            self._goal_distances.append(goal_distance)
            self._heading_errors.append(heading_error)
        gate = min(1.0, (goal_distance / float(self.params["d_safe"])) ** float(self.params["n"]))
        self._last_debug = {
            "F_att": float(np.linalg.norm(attractive)),
            "F_rep": float(np.linalg.norm(repulsive)),
            "F_norm": float(np.linalg.norm(force)),
            "min_clearance": min_clearance,
            "heading_error": heading_error,
            "mode": self._mode,
            "stuck": self._last_stuck,
            "escape_side": "left" if self._escape_side > 0 else "right" if self._escape_side < 0 else "",
            "escape_steps": self._escape_steps,
            "escape_count": self._escape_count,
            "stuck_count": self._stuck_count,
            "mode_switches": self._mode_switches,
            "narrow_active": self._narrow_active,
            "narrow_width": self._narrow_width,
            "d0_eff": self._narrow_d0,
            "narrow_blocked": self._narrow_blocked,
            "goal_distance": goal_distance,
            "gnron_gate": gate,
            "target_source": self._target_source,
            "portal_state": self._portal_state,
            "portal_steps": self._portal_steps,
            "portal_count": self._portal_count,
            "portal_crossings": self._portal_crossings,
            "portal_width": self._portal.width if self._portal is not None else -1.0,
            "portal_cooldown": self._portal_cooldown,
            "portal_reject_reason": self._portal_reject_reason,
            "portal_attempts": self._portal_last_attempt,
            "portal_locked": self._portal_locked,
            "portal_lock_count": self._portal_lock_count,
        }
        return action

    def debug(self) -> dict[str, object]:
        if not (self.params["use_escape"] or self.params["use_gnron"] or self.params["use_narrow"]):
            base = super().debug()
            base.update({
                "mode": "NORMAL",
                "stuck": False,
                "escape_side": "",
                "escape_steps": 0,
                "escape_count": 0,
                "stuck_count": 0,
                "mode_switches": 0,
                "narrow_active": False,
                "narrow_width": math.inf,
                "d0_eff": float(self.params["d0"]),
                "narrow_blocked": False,
                "target_source": "goal",
                "portal_state": "IDLE",
                "portal_steps": 0,
                "portal_count": 0,
                "portal_crossings": 0,
                "portal_width": -1.0,
                "portal_cooldown": 0,
                "portal_reject_reason": "",
                "portal_attempts": 0,
                "portal_locked": False,
                "portal_lock_count": 0,
            })
            return base
        return self._last_debug.copy()
