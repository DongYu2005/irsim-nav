"""NavEnv：对 IR-SIM 的封装（任务书 5.4）。

负责构建观测、给 act() 计时、裁剪动作、步进仿真、终止判定和记录轨迹。
单车只是 N=1 的特例，所有逻辑都按多车写。

每一步的顺序：
  1. 为每辆还在运行的车构建观测（同一时刻的快照，邻居消息是上一步广播的）；
  2. 用 time.perf_counter() 只给 act() 这一个调用计时；
  3. 把动作裁剪到 v ∈ [0, 1]、ω ∈ [−1.5, 1.5]，记录是否发生了裁剪；
  4. 调用 env.step(...)；已结束的车动作强制为 (0, 0)；
  5. 读取状态，做终止判定（碰撞 > 成功 > 超时）。
"""
from __future__ import annotations

import copy
import math
import time
import warnings
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import numpy as np
from shapely.geometry import LineString, Polygon

import irsim

from nav.controllers.base import Controller
from nav.geometry import ObstacleMap
from nav.scene_io import load_scene
from nav.types import (
    GOAL_TOLERANCE,
    MAX_TIME,
    TRAJ_FIELDS,
    V_MAX,
    V_MIN,
    W_MAX,
    NeighborInfo,
    Observation,
    Pose,
    SceneInfo,
)

_CLIP_TOL = 1e-9
# 回合内部的结束原因 -> 邻居看到的状态（超时是所有剩余的车同时发生的，邻居看不到）
_NEIGHBOR_STATUS = {None: "running", "success": "arrived", "collision": "collided"}


@dataclass
class RobotResult:
    """一辆车在一个回合里的结果。"""

    robot_id: int
    end_reason: str                 # success | collision | timeout
    collision_with: str             # obstacle | robot | ""
    collision_source: str           # irsim | shapely | both | ""
    steps: int                      # 这辆车实际执行的步数
    sim_time: float                 # 这辆车结束时的仿真时间
    path_length: float
    min_clearance: float            # 全程到静态障碍（含边界墙）的最小距离 − 车半径
    min_robot_clearance: float | None   # 全程到其他车的最小间距（圆心距 − 两个半径）；单车时为 None
    decision_ms: np.ndarray         # 每步 act() 的耗时，长度 = steps
    n_clipped: int
    traj: dict[str, np.ndarray]     # TRAJ_FIELDS 里的各列，长度 = steps + 1（最后一行是终止位姿）
    debug: list[dict]               # 每步 controller.debug() 的内容（空 dict 不记录）

    @property
    def success(self) -> bool:
        return self.end_reason == "success"


class NavEnv:
    """一个回合的仿真环境。

    参数
    ----
    scene : SceneInfo，或世界 YAML 的路径。
    sensing_radius : 感知半径 [m]。None 表示不限（单车时无所谓）。邻居按圆心距离筛选。
    max_time : 超时上限 [s]，默认 120。
    display : 是否开窗口显示（演示用）。批量实验保持 False，走 IR-SIM 的 headless 模式。
    save_ani : 是否在 close() 时保存动画。
    """

    def __init__(
        self,
        scene: SceneInfo | Path | str,
        *,
        sensing_radius: float | None = None,
        max_time: float = MAX_TIME,
        display: bool = False,
        save_ani: bool = False,
        log_level: str = "ERROR",
    ):
        self.scene: SceneInfo = scene if isinstance(scene, SceneInfo) else load_scene(scene)
        self.sensing_radius = None if sensing_radius is None else float(sensing_radius)
        self.max_time = float(max_time)
        self.display = bool(display)
        self.save_ani = bool(save_ani)
        self.dt = self.scene.step_time
        self.max_steps = max(1, int(round(self.max_time / self.dt)))
        self.n_robots = self.scene.n_robots
        self.radius = self.scene.robot_radius
        self.obstacles: ObstacleMap = self.scene.obstacles
        self._goals = [r.goal for r in self.scene.robots]

        headless = not (self.display or self.save_ani)
        # 绝对路径：不依赖 IR-SIM 按调用脚本目录去找文件
        self._env = irsim.make(
            str(self.scene.yaml_path), headless=headless, display=self.display, save_ani=self.save_ani, log_level=log_level
        )
        self._closed = False
        self._check_consistency()

        n = self.n_robots
        self._step = 0
        self._end_reason: list[str | None] = [None] * n
        self._collision_with = [""] * n
        self._collision_source = [""] * n
        self._end_step = [0] * n
        self._messages: list[dict] = [{} for _ in range(n)]
        self._rows: list[list[tuple]] = [[] for _ in range(n)]
        self._debug: list[list[dict]] = [[] for _ in range(n)]
        self._final_pose: list[tuple[float, float, float] | None] = [None] * n
        self._min_robot_clearance = [math.inf] * n
        self.arrive_mismatch = 0        # 我们的到达判定与 IR-SIM 的 arrive 标志不一致的次数（交叉检查）

        self._terminate(first=True)     # 起点就在目标内或已经压到障碍的退化情况

    # ------------------------------------------------------------------ #
    # 基本量
    # ------------------------------------------------------------------ #
    @property
    def t(self) -> float:
        return self._step * self.dt

    @property
    def step_count(self) -> int:
        return self._step

    @property
    def done(self) -> bool:
        return all(r is not None for r in self._end_reason)

    def is_active(self, robot_id: int) -> bool:
        return self._end_reason[robot_id] is None

    def _pose(self, i: int) -> tuple[float, float, float]:
        s = self._env.robot_list[i].state
        return float(s[0, 0]), float(s[1, 0]), float(s[2, 0])

    def _velocity(self, i: int) -> tuple[float, float]:
        v = self._env.robot_list[i].velocity
        return float(v[0, 0]), float(v[1, 0])

    # ------------------------------------------------------------------ #
    # 一致性核对：我们从 YAML 解析的几何 / 约束必须和 IR-SIM 实际仿真的一样
    # ------------------------------------------------------------------ #
    def _check_consistency(self) -> None:
        env, sc = self._env, self.scene
        errs: list[str] = []
        if len(env.robot_list) != sc.n_robots:
            errs.append(f"IR-SIM 里有 {len(env.robot_list)} 辆车，meta 里是 {sc.n_robots}")
        for i, (rb, spec) in enumerate(zip(env.robot_list, sc.robots)):
            if not np.allclose(rb.state[:3, 0], spec.start, atol=1e-6):
                errs.append(f"robot[{i}] 起点不一致：IR-SIM {rb.state[:3, 0].tolist()}，meta {spec.start}")
            if not np.allclose(np.asarray(rb.goal).reshape(-1)[:2], spec.goal, atol=1e-6):
                errs.append(f"robot[{i}] 目标不一致")
            if abs(float(rb.radius) - sc.robot_radius) > 1e-9:
                errs.append(f"robot[{i}] 半径 {rb.radius} != {sc.robot_radius}")
            if not np.allclose(rb.vel_min.reshape(-1), [V_MIN, -W_MAX]) or not np.allclose(rb.vel_max.reshape(-1), [V_MAX, W_MAX]):
                errs.append(f"robot[{i}] 速度范围与题目不一致")
            if not np.isinf(rb.info.acce).all():
                errs.append(f"robot[{i}] 设置了 acce，环境不应限制加速度")
        ours, theirs = sc.obstacles.shapes, ObstacleMap.from_irsim(env).shapes
        if len(ours) != len(theirs):
            errs.append(f"障碍数量不一致：解析出 {len(ours)} 个，IR-SIM 里 {len(theirs)} 个")
        else:
            for k, (a, b) in enumerate(zip(ours, theirs)):
                if a["kind"] != b["kind"]:
                    errs.append(f"obstacle[{k}] 类型不一致：{a['kind']} vs {b['kind']}")
                elif a["kind"] == "circle":
                    if not np.allclose(a["center"], b["center"], atol=1e-6) or abs(a["radius"] - b["radius"]) > 1e-6:
                        errs.append(f"obstacle[{k}] 圆不一致")
                elif a["kind"] == "polygon":
                    if Polygon(a["vertices"]).symmetric_difference(Polygon(b["vertices"])).area > 1e-6:
                        errs.append(f"obstacle[{k}] 多边形不一致")
                elif LineString(a["vertices"]).hausdorff_distance(LineString(b["vertices"])) > 1e-6:
                    errs.append(f"obstacle[{k}] 折线不一致")
        if abs(float(env.step_time) - self.dt) > 1e-9:
            errs.append(f"step_time {env.step_time} != {self.dt}")
        if errs:
            self.close()
            raise RuntimeError(f"{sc.yaml_path.name}: 场景解析结果与 IR-SIM 不一致：\n  - " + "\n  - ".join(errs))

    # ------------------------------------------------------------------ #
    # 观测
    # ------------------------------------------------------------------ #
    def observe(self, robot_id: int) -> Observation:
        """第 robot_id 辆车在当前时刻的观测。"""
        x, y, th = self._pose(robot_id)
        neighbors = []
        for j in range(self.n_robots):
            if j == robot_id:
                continue
            xj, yj, thj = self._pose(j)
            if self.sensing_radius is not None and math.hypot(xj - x, yj - y) > self.sensing_radius:
                continue
            neighbors.append(
                NeighborInfo(
                    robot_id=j,
                    pose=Pose(xj, yj, thj),
                    velocity=self._velocity(j),
                    radius=self.radius,
                    message=copy.deepcopy(self._messages[j]),   # 深拷贝：车与车之间不共享内存
                    status=_NEIGHBOR_STATUS.get(self._end_reason[j], "running"),
                )
            )
        return Observation(
            t=self.t,
            robot_id=robot_id,
            pose=Pose(x, y, th),
            velocity=self._velocity(robot_id),
            goal=self._goals[robot_id],
            radius=self.radius,
            obstacles=self.obstacles,
            neighbors=tuple(neighbors),
        )

    # ------------------------------------------------------------------ #
    # 步进
    # ------------------------------------------------------------------ #
    @staticmethod
    def clip_action(v: float, w: float) -> tuple[float, float, bool]:
        """裁剪到 v ∈ [0, 1]、ω ∈ [−1.5, 1.5]。返回 (v, w, 是否发生了裁剪)。"""
        if not (math.isfinite(v) and math.isfinite(w)):
            raise ValueError(f"控制器输出了非有限值：v={v}, w={w}")
        vc = min(max(v, V_MIN), V_MAX)
        wc = min(max(w, -W_MAX), W_MAX)
        return vc, wc, (abs(vc - v) > _CLIP_TOL or abs(wc - w) > _CLIP_TOL)

    def step(self, controllers: Sequence[Controller]) -> bool:
        """所有车各走一步。controllers[i] 是第 i 辆车的控制器。返回回合是否结束。"""
        if self.done:
            raise RuntimeError("回合已经结束")
        if len(controllers) != self.n_robots:
            raise ValueError(f"需要 {self.n_robots} 个控制器，收到 {len(controllers)} 个")
        active = [i for i in range(self.n_robots) if self._end_reason[i] is None]
        t_now = self.t

        # 1. 先给所有车构建观测，保证大家看到的是同一时刻的快照
        observations = {i: self.observe(i) for i in active}

        cmds = [[0.0, 0.0] for _ in range(self.n_robots)]    # 已结束的车强制 (0, 0)
        pending: dict[int, tuple] = {}
        for i in active:
            obs = observations[i]
            # 2. 只给 act() 计时
            t0 = time.perf_counter()
            action = controllers[i].act(obs)
            ms = (time.perf_counter() - t0) * 1e3
            # 3. 裁剪
            v, w, clipped = self.clip_action(float(action.v), float(action.w))
            cmds[i] = [v, w]
            pending[i] = (t_now, obs.pose.x, obs.pose.y, obs.pose.theta, v, w, ms, clipped)

        # 4. 步进（机器人在 IR-SIM 里的 id 是 0..N-1，按顺序下发）
        self._env.step(cmds, action_id=0)
        self._step += 1
        if self.display or self.save_ani:
            self._env.render()

        new_messages = [{} for _ in range(self.n_robots)]    # 已结束的车不再广播
        for i in active:
            t_, x, y, th, v, w, ms, clipped = pending[i]
            v_real, w_real = self._velocity(i)
            self._rows[i].append((t_, x, y, th, v, w, v_real, w_real, ms, float(clipped)))
            msg = controllers[i].message()
            if not isinstance(msg, dict):
                raise TypeError(f"{type(controllers[i]).__name__}.message() 必须返回 dict")
            new_messages[i] = copy.deepcopy(msg)
            dbg = controllers[i].debug()
            if dbg:
                self._debug[i].append({"step": self._step - 1, "t": round(t_now, 6), **dbg})
        self._messages = new_messages      # 下一步才能被邻居看到：一步延迟

        # 5. 终止判定
        self._terminate()
        return self.done

    def _terminate(self, first: bool = False) -> None:
        poses = [self._pose(i) for i in range(self.n_robots)]
        centers = np.array([[p[0], p[1]] for p in poses])
        d_obs = self.obstacles.distance(centers) - self.radius
        for i in range(self.n_robots):
            if self._end_reason[i] is not None:
                continue
            rb = self._env.robot_list[i]
            x, y, _ = poses[i]
            gaps = [
                math.hypot(x - poses[j][0], y - poses[j][1]) - 2 * self.radius
                for j in range(self.n_robots) if j != i
            ]
            if gaps:        # 这辆车还在跑：把这一时刻与其他车（含已结束的）的间距计入全程最小值
                self._min_robot_clearance[i] = min(self._min_robot_clearance[i], min(gaps))

            # 碰撞：IR-SIM 的标志 和 shapely 距离 双保险
            irsim_hit = bool(rb.collision) and not first
            irsim_roles = {getattr(o, "role", "obstacle") for o in getattr(rb, "collision_obj", [])} if irsim_hit else set()
            shp_obstacle = bool(d_obs[i] < 0.0)
            shp_robot = any(g < 0.0 for g in gaps)
            shp_hit = shp_obstacle or shp_robot
            dist_goal = math.hypot(x - self._goals[i][0], y - self._goals[i][1])
            reached = dist_goal < GOAL_TOLERANCE

            if not first and bool(rb.arrive) != reached:
                self.arrive_mismatch += 1
                warnings.warn(
                    f"{self.scene.scene_id} robot {i}: 到达判定与 IR-SIM 的 arrive 标志不一致"
                    f"（距离 {dist_goal:.6f}，IR-SIM arrive={bool(rb.arrive)}）",
                    RuntimeWarning,
                    stacklevel=2,
                )

            if irsim_hit or shp_hit:
                self._end_reason[i] = "collision"
                # 同时碰到障碍和车时记 obstacle
                with_obstacle = shp_obstacle or bool(irsim_roles - {"robot"})
                self._collision_with[i] = "obstacle" if with_obstacle else "robot"
                self._collision_source[i] = "both" if (irsim_hit and shp_hit) else ("irsim" if irsim_hit else "shapely")
            elif reached:
                self._end_reason[i] = "success"
            elif self._step >= self.max_steps:
                self._end_reason[i] = "timeout"
            if self._end_reason[i] is not None:
                self._end_step[i] = self._step
                self._final_pose[i] = poses[i]

    # ------------------------------------------------------------------ #
    # 结果
    # ------------------------------------------------------------------ #
    def results(self) -> list[RobotResult]:
        """每辆车的结果。回合结束后调用。"""
        if not self.done:
            raise RuntimeError("回合还没结束")
        out = []
        nan = float("nan")
        for i in range(self.n_robots):
            x, y, th = self._final_pose[i]  # type: ignore[misc]
            rows = self._rows[i] + [(self._end_step[i] * self.dt, x, y, th, nan, nan, nan, nan, nan, 0.0)]
            arr = np.asarray(rows, dtype=float)
            traj = {name: arr[:, k].copy() for k, name in enumerate(TRAJ_FIELDS)}
            traj["clipped"] = traj["clipped"].astype(np.int8)
            xy = arr[:, 1:3]
            out.append(
                RobotResult(
                    robot_id=i,
                    end_reason=self._end_reason[i],  # type: ignore[arg-type]
                    collision_with=self._collision_with[i],
                    collision_source=self._collision_source[i],
                    steps=self._end_step[i],
                    sim_time=round(self._end_step[i] * self.dt, 6),
                    path_length=float(np.hypot(*np.diff(xy, axis=0).T).sum()),
                    min_clearance=float((self.obstacles.distance(xy) - self.radius).min()),
                    min_robot_clearance=self._min_robot_clearance[i] if self.n_robots > 1 else None,
                    decision_ms=arr[:-1, 8].copy(),
                    n_clipped=int(traj["clipped"].sum()),
                    traj=traj,
                    debug=self._debug[i],
                )
            )
        return out

    # ------------------------------------------------------------------ #
    def animation_dir(self) -> str | None:
        """save_ani=True 时 IR-SIM 保存动画的目录（尽力而为，取不到返回 None）。"""
        return getattr(getattr(self._env, "_path_manager", None), "ani_path", None)

    def close(self, ending_time: float = 1.0, **ani_kwargs: Any) -> None:
        """结束仿真。save_ani=True 时在这里保存动画；display=True 时窗口停留 ending_time 秒。"""
        if self._closed:
            return
        self._closed = True
        self._env.end(ending_time, **ani_kwargs)

    def __enter__(self) -> "NavEnv":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()
