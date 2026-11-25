"""多车去中心化避障：路径跟踪 DWA + 可替换的协商层。

五种方法共用同一套底层（A* 全局路径 + DWA 沿路径走、把邻居当静止圆），只有协商规则不同：

    mr_naive      不协商（"朴素 DWA"）
    mr_right      不通信，靠约定：前方有车就向右偏
    mr_prio_id    预约 + 固定优先级：编号小的先走
    mr_prio_dist  预约 + 距离优先：离冲突区近的先走，一样近比编号
    mr_fcfs       预约 + 先到先得（取号）：每辆车一个号 = 它进入冲突的时刻，号小的先走，同号比编号

先到先得的另外两个版本是对照组，用来说明 mr_fcfs 为什么要这样设计：

    mr_fcfs_nolock  每个格子一个时间戳（第一次声明它的时间），每一步都重新比较。
                    对向行驶时胜负会在门里翻转 -> 死锁。
    mr_fcfs_cell    每个格子一个时间戳 + 加锁。解决了翻转，但每对车比的是不同的格子，
                    胜负关系可以成环（A 赢 B、B 赢 C、C 赢 A）-> 多车时互相等。

预约式协商（后三种）的做法
----
1. 每辆车每步把"自己路径前方 reserve_dist 米内要经过的格子"广播出去，每个格子带一个排序键
   （固定为 0 / 沿路径到这个格子的距离 / 自己的号 / 第一次声明这个格子的时间）。
2. 收到邻居上一步的广播后，拿它和**自己上一步的广播**比（不是和自己当前的打算比）：
   这样两辆车比较的是同一对消息，得出的结论必然一致，不会出现"都以为自己赢了"。
   找出双方都要的格子（争用格），**一对车之间只分一次胜负**：各自取争用格里最小的键来比，
   键小的赢；键相同编号小的赢。按整段而不是逐格分胜负，是为了避免"你占门的这半、
   我占那半、互相等"的死锁——车不能倒车，进去了就退不出来。
   **加锁**：胜负一旦分出，只要这对车之间还有争用格就不再重新比较。否则对向行驶时会翻转：
   赢家穿过门之后，前方的格子是对方"更早"声明的，赢家反而变成要让行的一方，可它正堵在门里。
3. 输的一方把赢家声明的**全部**格子当成禁入区交给 DWA（已经压着的格子除外），
   于是它会在冲突区外停下等，或者绕开。它自己的声明保留，相当于排队。
4. 赢家什么都不用做；它通过之后不再声明那些格子，输的一方自然放行。

所有信息都来自 obs：自己的位姿、静态障碍、感知半径内邻居的位姿 / 状态 / 上一步的广播。
全局路径只用静态障碍规划，不知道其他车的目标。
"""
from __future__ import annotations

import math

import numpy as np

from nav.controllers.dwa import DWAController
from nav.multi.planner import plan_path, resample
from nav.types import Action, Observation

_SPACING = 0.1          # 路径点间距 [m]
_LOS_SAMPLES = 24       # 判断"从当前位置到前视点的直线是否通畅"时每条线段取的点数


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class PathDWA(DWAController):
    """路径跟踪 DWA，不协商。多车实验里的"朴素 DWA"，也是其他策略的基类。

    在 DWA 的参数之外（见 DWAController），还有：

    lookahead    : 前视距离 [m]。DWA 的朝向代价瞄准路径上前方这么远、并且直线可达的点。
                   应当大于 V_MAX × predict_time，否则预测轨迹会冲过前视点。
    plan_res     : A* 栅格分辨率 [m]。
    plan_margin  : 规划时在车半径之外再留的余量 [m]。
    cell_size    : 预约用的格子边长 [m]。
    reserve_dist : 预约路径前方多远的格子 [m]。
    right_dist, right_angle : 只有 mr_right 用。前方 right_dist 米内有车时，
                   把前视点绕自己向右转 right_angle 弧度。
    """

    name = "mr_naive"
    default_params_file = "configs/methods/dwa_multi.yaml"
    strategy: str | None = None         # None | "id" | "dist" | "ticket" | "cell_time"
    sticky: bool = True                 # 预约的胜负是否加锁（见模块说明）
    use_right_rule: bool = False

    def __init__(
        self,
        *,
        lookahead: float,
        plan_res: float,
        plan_margin: float,
        cell_size: float,
        reserve_dist: float,
        right_dist: float,
        right_angle: float,
        **dwa_params,
    ):
        super().__init__(**dwa_params)
        extra = dict(
            lookahead=float(lookahead), plan_res=float(plan_res), plan_margin=float(plan_margin),
            cell_size=float(cell_size), reserve_dist=float(reserve_dist),
            right_dist=float(right_dist), right_angle=float(right_angle),
        )
        self.params.update(extra)
        for k, v in extra.items():
            setattr(self, k, v)
        self.robot_id = 0
        self.path = np.zeros((1, 2))
        self.idx = 0
        self.planned = False
        self._carrot = (0.0, 0.0)
        self._extras = None
        self._claim_t: dict[tuple[int, int], float] = {}
        self._prev_keys: dict[tuple[int, int], float] = {}
        self._order: dict[int, bool] = {}
        self._ticket = 0.0
        self._msg: dict = {}
        self._nego: dict = {}

    # ------------------------------------------------------------------ #
    def reset(self, scene, robot_id: int) -> None:
        super().reset(scene, robot_id)
        self.robot_id = robot_id
        spec = scene.robots[robot_id]           # 只用自己的起点和目标
        start, goal = spec.start[:2], spec.goal
        path = None
        for margin in (self.plan_margin, self.safety_margin):       # 窄门处余量太大可能找不到路，放宽一次
            path = plan_path(scene.obstacles, start, goal, scene.robot_radius, margin=margin, res=self.plan_res, spacing=_SPACING)
            if path is not None:
                break
        self.planned = path is not None
        if path is None:                         # 实在找不到就退化成直线，交给 DWA
            path = resample(np.array([start, goal], dtype=float), _SPACING)
        self.path = path
        self.idx = 0
        self._claim_t = {}
        self._prev_keys = {}
        self._order = {}
        self._ticket = 0.0
        self._msg = {}
        self._nego = {}

    # ------------------------------------------------------------------ #
    # 路径跟踪
    # ------------------------------------------------------------------ #
    def _advance(self, pos: np.ndarray) -> None:
        """把 idx 推进到路径上离自己最近的点（只向前找，不回退）。"""
        hi = min(len(self.path), self.idx + 40)
        d = np.hypot(self.path[self.idx:hi, 0] - pos[0], self.path[self.idx:hi, 1] - pos[1])
        self.idx += int(np.argmin(d))

    def _pick_carrot(self, obs: Observation, pos: np.ndarray) -> tuple[float, float]:
        """前视点：路径上前方 lookahead 以内、从当前位置直线可达的最远的点。"""
        last = len(self.path) - 1
        if self.idx >= last:
            return obs.goal
        far = min(last, self.idx + int(round(self.lookahead / _SPACING)))
        cand = list(range(far, self.idx, -3))
        targets = self.path[cand]                                       # [C, 2]
        ts = np.linspace(0.0, 1.0, _LOS_SAMPLES)[None, :, None]
        pts = pos[None, None, :] + ts * (targets[:, None, :] - pos[None, None, :])
        d = obs.obstacles.distance(pts.reshape(-1, 2)).reshape(len(cand), _LOS_SAMPLES)
        ok = d.min(axis=1) > obs.radius + self.safety_margin
        k = cand[int(np.argmax(ok))] if ok.any() else min(last, self.idx + 2)
        return obs.goal if k == last else (float(self.path[k, 0]), float(self.path[k, 1]))

    def _right_rule(self, obs: Observation, pos: np.ndarray, carrot: tuple[float, float]) -> tuple[float, float]:
        for nb in obs.neighbors:
            if nb.status != "running":
                continue
            dx, dy = nb.pose.x - pos[0], nb.pose.y - pos[1]
            if math.hypot(dx, dy) > self.right_dist:
                continue
            if abs(_wrap(math.atan2(dy, dx) - obs.pose.theta)) < math.pi / 2:      # 在前方
                c, s = math.cos(-self.right_angle), math.sin(-self.right_angle)
                vx, vy = carrot[0] - pos[0], carrot[1] - pos[1]
                self._nego = {"right": True}
                return (pos[0] + c * vx - s * vy, pos[1] + s * vx + c * vy)
        return carrot

    # ------------------------------------------------------------------ #
    # 预约式协商
    # ------------------------------------------------------------------ #
    def _intent(self, obs: Observation, pos: np.ndarray) -> dict[tuple[int, int], float]:
        """自己接下来要经过的格子 -> 沿路径到它的距离。按车体宽度扫过去，不只是路径中心线。"""
        n = int(round(self.reserve_dist / _SPACING))
        pts = np.vstack([pos[None, :], self.path[self.idx:self.idx + n + 1]])
        r, cs = obs.radius, self.cell_size
        cells: dict[tuple[int, int], float] = {}
        for k, (x, y) in enumerate(pts):
            dist = max(0, k - 1) * _SPACING
            for dx in (-r, 0.0, r):
                for dy in (-r, 0.0, r):
                    cells.setdefault((int(math.floor((x + dx) / cs)), int(math.floor((y + dy) / cs))), dist)
        return cells

    def _negotiate(self, obs: Observation, pos: np.ndarray) -> None:
        intent = self._intent(obs, pos)
        # 排序键：越小越优先
        if self.strategy == "cell_time":
            self._claim_t = {c: self._claim_t.get(c, obs.t) for c in intent}      # 持续声明的格子保留最初的时间
            keys = self._claim_t
        elif self.strategy == "ticket":
            keys = dict.fromkeys(intent, self._ticket)                            # 整辆车一个号
        elif self.strategy == "dist":
            keys = intent
        else:                                                                     # "id"：键都一样，只比编号
            keys = dict.fromkeys(intent, 0.0)
        now = {c: round(float(keys[c]), 3) for c in intent}
        self._msg = {"cells": [[c[0], c[1], k] for c, k in now.items()]}
        prev, self._prev_keys = self._prev_keys, now     # 比较用自己上一步广播的内容

        forbidden: set[tuple[int, int]] = set()
        yield_to, active = [], set()
        for nb in obs.neighbors:
            cells = nb.message.get("cells") if nb.status == "running" else None
            if not cells or not prev:
                continue
            theirs = {(int(c[0]), int(c[1])): float(c[2]) for c in cells}
            contested = prev.keys() & theirs.keys()
            if not contested:
                continue
            active.add(nb.robot_id)
            lose = self._order.get(nb.robot_id) if self.sticky else None
            if lose is None:
                mine = (min(prev[c] for c in contested), self.robot_id)
                other = (min(theirs[c] for c in contested), nb.robot_id)
                lose = other < mine
                if self.sticky:
                    self._order[nb.robot_id] = lose
            if lose:                            # 我输了：对方声明的格子全部禁入
                forbidden |= theirs.keys()
                yield_to.append(nb.robot_id)
        self._order = {j: v for j, v in self._order.items() if j in active}     # 没有争用格了就解锁
        if not active:                          # 不在任何冲突里：号跟着时间走；一进入冲突就停在那一刻
            self._ticket = obs.t

        self._nego = {"n_claim": len(intent), "n_forbid": len(forbidden), "yield_to": yield_to}
        if not forbidden:
            return
        cs = self.cell_size
        rad = cs * math.sqrt(2.0) / 2.0         # 用外接圆盖住整个格子
        discs = np.array([((c[0] + 0.5) * cs, (c[1] + 0.5) * cs, rad) for c in sorted(forbidden)])
        # 已经压着的格子不算禁入，否则车会被自己脚下的格子卡死
        gap = np.hypot(discs[:, 0] - pos[0], discs[:, 1] - pos[1]) - rad - obs.radius - self.safety_margin
        self._extras = discs[gap > 1e-6]

    # ------------------------------------------------------------------ #
    def act(self, obs: Observation) -> Action:
        pos = np.array([obs.pose.x, obs.pose.y])
        self._advance(pos)
        self._extras, self._nego = None, {}
        carrot = self._pick_carrot(obs, pos)
        if self.use_right_rule:
            carrot = self._right_rule(obs, pos, carrot)
        self._carrot = carrot
        if self.strategy is not None:
            self._negotiate(obs, pos)
        return super().act(obs)

    def goal_for(self, obs: Observation) -> tuple[float, float]:
        return self._carrot

    def extra_discs(self, obs: Observation):
        return self._extras

    def message(self) -> dict:
        return self._msg if self.strategy is not None else {}

    def debug(self) -> dict:
        return {**super().debug(), **self._nego}


class RightRuleDWA(PathDWA):
    """不通信的约定：前方有车就向右偏（类似靠右行驶）。"""

    name = "mr_right"
    use_right_rule = True


class PriorityIdDWA(PathDWA):
    """预约 + 固定优先级：编号小的先走。"""

    name = "mr_prio_id"
    strategy = "id"


class FcfsDWA(PathDWA):
    """预约 + 先到先得（取号）：先进入冲突的车先走；同时进入时编号小的先走。"""

    name = "mr_fcfs"
    strategy = "ticket"


class FcfsCellDWA(PathDWA):
    """对照组：每个格子一个时间戳 + 加锁。多车时胜负关系可能成环。"""

    name = "mr_fcfs_cell"
    strategy = "cell_time"


class PriorityDistDWA(PathDWA):
    """预约 + 距离优先：沿路径离争用格近的先走；一样近时编号小的先走。"""

    name = "mr_prio_dist"
    strategy = "dist"


class FcfsNoLockDWA(FcfsCellDWA):
    """对照组：每个格子一个时间戳，不加锁，每一步重新比较。对向行驶时会在门里翻转而死锁。"""

    name = "mr_fcfs_nolock"
    sticky = False


MULTI_CONTROLLERS = (PathDWA, RightRuleDWA, PriorityIdDWA, PriorityDistDWA, FcfsDWA, FcfsCellDWA, FcfsNoLockDWA)
