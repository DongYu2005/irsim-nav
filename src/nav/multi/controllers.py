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

第二轮加的两个机制（方法名带 2 的启用，原来的方法不变，方便对照）
----
- 预约延伸（extend_narrow）：预约范围的末端如果落在"窄处"（路径点离障碍不到 narrow_dist，
  两辆车没法错车的地方），就一直延伸到窄处的出口再多 0.5 m。于是一条走廊会被当成一个整体来抢，
  而不是两辆车各自进去之后才发现对方。
- 主动让路（active_yield）：让行的车如果正压在赢家声明的格子上，就在周围 yield_reach 米内
  找最近的一块空地（不在任何赢家的格子里、不贴障碍、不贴别的车、直线可达）挪过去，
  而不是停在赢家的路上。挪开之后车已经不在原来的路径上了，所以不在让路、并且离路径超过
  0.4 m 时，从当前位置重新规划一次（每秒最多一次）。

    mr_prio_id2 / mr_prio_dist2 / mr_fcfs2   两个机制都启用
    mr_fcfs_ext / mr_fcfs_yield              只启用其中一个（看各自的贡献）

第三轮加的机制（方法名带 3 的启用，在 2 的基础上）
----
- 倒退让路（retreat）：主动让路时如果周围找不到空地（典型情况是在走廊里迎面碰上、且感知半径小，
  听到对方时两辆车都已经进了走廊），就原地掉头，沿自己走过的路（记录下来的轨迹）退回去，
  一直退到第一个"不在赢家声明的格子里、也不贴障碍和别的车"的点。车不能倒车，但能原地转向，
  所以"掉头往回开"总是可行的。
- 退路广播：正在倒退的车把自己的退路（要经过的格子）放进广播。别的车如果正压在这条退路上，
  也跟着让开（找空地或者同样倒退）；没压着的把退路当禁入区。这解决的是"一边两辆车排队进走廊，
  前一辆要退、后一辆堵着它"的连环堵。

    mr_prio_id3 / mr_fcfs3   在 mr_prio_id2 / mr_fcfs2 的基础上加倒退让路和退路广播

所有信息都来自 obs：自己的位姿、静态障碍、感知半径内邻居的位姿 / 状态 / 上一步的广播。
全局路径只用静态障碍规划，不知道其他车的目标。
"""
from __future__ import annotations

import math

import numpy as np

from nav.controllers.dwa import DWAController
from nav.multi.planner import plan_path, resample
from nav.types import W_MAX, Action, Observation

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
    narrow_dist  : 路径点离障碍表面不到这么远就算"窄处" [m]（只有启用预约延伸的方法用）。
    yield_reach  : 主动让路时在多大范围内找空地 [m]（只有启用主动让路的方法用）。
    """

    name = "mr_naive"
    default_params_file = "configs/methods/dwa_multi.yaml"
    strategy: str | None = None         # None | "id" | "dist" | "ticket" | "cell_time"
    sticky: bool = True                 # 预约的胜负是否加锁（见模块说明）
    extend_narrow: bool = False         # 预约是否延伸到窄处的出口
    active_yield: bool = False          # 让行时是否主动挪出赢家的格子
    retreat: bool = False               # 周围没有空地时是否沿来路倒退（需要 active_yield）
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
        narrow_dist: float,
        yield_reach: float,
        **dwa_params,
    ):
        super().__init__(**dwa_params)
        extra = dict(
            lookahead=float(lookahead), plan_res=float(plan_res), plan_margin=float(plan_margin),
            cell_size=float(cell_size), reserve_dist=float(reserve_dist),
            right_dist=float(right_dist), right_angle=float(right_angle),
            narrow_dist=float(narrow_dist), yield_reach=float(yield_reach),
        )
        self.params.update(extra)
        for k, v in extra.items():
            setattr(self, k, v)
        self.robot_id = 0
        self._last_replan = 0.0
        self._was_evading = False
        self._narrow = np.zeros(1, dtype=bool)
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
        self._trail: list[np.ndarray] = []
        self._backing = False
        self._back_path: np.ndarray | None = None
        self._prev_inside = False

    # ------------------------------------------------------------------ #
    def reset(self, scene, robot_id: int) -> None:
        super().reset(scene, robot_id)
        self.robot_id = robot_id
        spec = scene.robots[robot_id]           # 只用自己的起点和目标
        self.planned = self._plan(scene.obstacles, spec.start[:2], spec.goal, scene.robot_radius)
        self._last_replan = 0.0
        self._was_evading = False
        self._claim_t = {}
        self._prev_keys = {}
        self._order = {}
        self._ticket = 0.0
        self._msg = {}
        self._nego = {}
        self._trail = [np.array(spec.start[:2], dtype=float)]
        self._backing = False
        self._back_path = None
        self._prev_inside = False

    def _plan(self, obstacles, start, goal, radius: float, fallback: bool = True, greedy: float = 1.0) -> bool:
        """规划（或重新规划）全局路径。成功返回 True；失败时 fallback=True 退化成直线，否则保留原路径。"""
        path = None
        for margin in (self.plan_margin, self.safety_margin):       # 窄门处余量太大可能找不到路，放宽一次
            path = plan_path(obstacles, start, goal, radius, margin=margin, res=self.plan_res, spacing=_SPACING, greedy=greedy)
            if path is not None:
                break
        if path is None:
            if not fallback:
                return False
            path = resample(np.array([start, goal], dtype=float), _SPACING)     # 交给 DWA
        self.path = path
        self._narrow = obstacles.distance(path) < self.narrow_dist
        self.idx = 0
        return True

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
        last = len(self.path) - 1
        end = min(last, self.idx + int(round(self.reserve_dist / _SPACING)))
        if self.extend_narrow and self._narrow[end]:
            while end < last and self._narrow[end]:         # 一直延伸到窄处的出口
                end += 1
            end = min(last, end + 5)
        pts = np.vstack([pos[None, :], self.path[self.idx:end + 1]])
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
        prev_inside = self._prev_inside
        if self.retreat:                                 # 自己是否在窄处里面（第三轮：里面的车优先）
            self._prev_inside = float(obs.obstacles.distance(pos[None, :])[0]) < self.narrow_dist
            self._msg["inside"] = self._prev_inside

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
                theirs_inside = bool(nb.message.get("inside", False))
                if self.retreat and theirs_inside != prev_inside:
                    lose = theirs_inside             # 单车道规则：已经在窄处里面的车优先，外面的等
                else:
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
        pushed_by = []
        if self.retreat:                        # 别的车正在倒退：它的退路也是禁入区，压着的要让开
            for nb in obs.neighbors:
                back = nb.message.get("back") if nb.status == "running" else None
                if back and self.robot_id not in nb.message.get("yield_to", ()):     # 它在给我让路时不用管它的退路
                    forbidden |= {(int(c[0]), int(c[1])) for c in back}
                    pushed_by.append(nb.robot_id)

        self._nego = {"n_claim": len(intent), "n_forbid": len(forbidden), "yield_to": yield_to}
        if pushed_by:
            self._nego["pushed_by"] = pushed_by
        if not forbidden:
            return
        cs = self.cell_size
        rad = cs * math.sqrt(2.0) / 2.0         # 用外接圆盖住整个格子
        discs = np.array([((c[0] + 0.5) * cs, (c[1] + 0.5) * cs, rad) for c in sorted(forbidden)])
        # 已经压着的格子不算禁入，否则车会被自己脚下的格子卡死
        gap = np.hypot(discs[:, 0] - pos[0], discs[:, 1] - pos[1]) - rad - obs.radius - self.safety_margin
        self._extras = discs[gap > 1e-6]
        if self.active_yield and (gap <= 1e-6).any():       # 正压在赢家的格子上：挪开
            spot, back = None, None
            in_narrow = float(obs.obstacles.distance(pos[None, :])[0]) < self.narrow_dist
            if self.retreat and in_narrow:                  # 在窄处：沿来路退（来路一定走得通），不就地找空地
                spot, back = self._backtrack(obs, pos, discs)
            if spot is None:
                spot = self._free_spot(obs, pos, discs)
            if spot is None and self.retreat and not in_narrow:     # 开阔处也找不到空地：沿来路退
                spot, back = self._backtrack(obs, pos, discs)
            if spot is not None:
                self._carrot = spot
                self._extras = None             # 正在往外挪：禁入格不再当障碍，否则会被周围的格子围死在原地
                self._nego["evade"] = True
            if back:
                self._msg["back"] = back
                self._msg["yield_to"] = yield_to
                self._nego["retreat"] = True

    def _free_spot(self, obs: Observation, pos: np.ndarray, discs: np.ndarray) -> tuple[float, float] | None:
        """周围最近的一块可以等的空地；找不到返回 None。候选点按"由近到远、固定的角度顺序"排，结果确定。"""
        radii = np.arange(0.4, self.yield_reach + 1e-9, 0.4)
        angles = obs.pose.theta + np.arange(16) * (2 * math.pi / 16)
        cand = np.array([[pos[0] + r * math.cos(a), pos[1] + r * math.sin(a)] for r in radii for a in angles])
        r_me = obs.radius
        ok = obs.obstacles.distance(cand) >= r_me + 0.1
        d_disc = np.hypot(cand[:, 0, None] - discs[:, 0], cand[:, 1, None] - discs[:, 1]) - discs[:, 2]
        ok &= d_disc.min(axis=1) >= r_me + 0.1
        for nb in obs.neighbors:
            ok &= np.hypot(cand[:, 0] - nb.pose.x, cand[:, 1] - nb.pose.y) >= r_me + nb.radius + 0.2
        idx = np.flatnonzero(ok)
        if len(idx) == 0:
            return None
        ts = np.linspace(0.0, 1.0, 8)[None, :, None]
        seg = pos[None, None, :] + ts * (cand[idx][:, None, :] - pos[None, None, :])
        los = obs.obstacles.distance(seg.reshape(-1, 2)).reshape(len(idx), 8).min(axis=1) > r_me + self.safety_margin
        if self.retreat:
            # 第二轮的版本只检查这条直线不穿过障碍，没检查不穿过别的车，会选中"赢家身后"的空地，
            # 要过去就得穿过赢家。第三轮的方法（retreat=True）补上这一条；旧方法保持原样，前两轮的结果可以原样复现。
            for nb in obs.neighbors:
                d_nb = np.hypot(seg[..., 0] - nb.pose.x, seg[..., 1] - nb.pose.y).min(axis=1)
                los &= d_nb > r_me + nb.radius + self.safety_margin
        idx = idx[los]
        if len(idx) == 0:
            return None
        k = idx[0]                              # cand 已经按半径从小到大排好
        return float(cand[k, 0]), float(cand[k, 1])

    def _backtrack(self, obs: Observation, pos: np.ndarray, discs: np.ndarray):
        """沿自己走过的轨迹往回退。返回 (前视点, 退路上的格子列表)；轨迹太短时返回 (None, None)。

        退到哪：从最近走过的点往前找，第一个离障碍、禁入格、邻居都足够远的点；都不满足就退到轨迹起点。
        前视点：退路上 lookahead 以内、从当前位置直线可达的最远的点（和沿路径前进时的取法一样）。
        """
        if len(self._trail) < 2:
            return None, None
        trail = np.array(self._trail[::-1])                         # 从最近到最早
        r = obs.radius
        ok = obs.obstacles.distance(trail) >= r + 0.1
        d_disc = np.hypot(trail[:, 0, None] - discs[:, 0], trail[:, 1, None] - discs[:, 1]) - discs[:, 2]
        ok &= d_disc.min(axis=1) >= r + 0.1
        for nb in obs.neighbors:
            ok &= np.hypot(trail[:, 0] - nb.pose.x, trail[:, 1] - nb.pose.y) >= r + nb.radius + 0.2
        k = int(np.argmax(ok)) if ok.any() else len(trail) - 1
        route = trail[:k + 1]
        # 记录的轨迹点可能贴着墙，直接对着它们走容易在墙角卡住；用 A* 规划一条到退回点的路（走走廊中线），
        # 退回点不变就沿用，变了才重新规划。规划失败时退化成沿轨迹点走。
        target = route[-1]
        if self._back_path is None or np.hypot(*(self._back_path[-1] - target)) > 0.3:
            path = plan_path(obs.obstacles, pos, target, r, margin=self.safety_margin, res=self.plan_res, spacing=_SPACING, greedy=2.0)
            self._back_path = path if path is not None else None
        if self._back_path is not None:
            bp = self._back_path
            near = int(np.argmin(np.hypot(bp[:, 0] - pos[0], bp[:, 1] - pos[1])))
            route = bp[near:]
        arc = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(route, axis=0).T))]) + np.hypot(*(route[0] - pos))
        cand = np.flatnonzero(arc <= self.lookahead)[::-1]
        if len(cand) == 0:
            cand = np.array([0])
        ts = np.linspace(0.0, 1.0, _LOS_SAMPLES)[None, :, None]
        pts = pos[None, None, :] + ts * (route[cand][:, None, :] - pos[None, None, :])
        d = obs.obstacles.distance(pts.reshape(-1, 2)).reshape(len(cand), _LOS_SAMPLES)
        los = d.min(axis=1) > r + self.safety_margin
        j = cand[int(np.argmax(los))] if los.any() else cand[-1]
        cs = self.cell_size
        cells = {(int(math.floor((x + dx) / cs)), int(math.floor((y + dy) / cs)))
                 for x, y in route for dx in (-r, 0.0, r) for dy in (-r, 0.0, r)}
        return (float(route[j, 0]), float(route[j, 1])), [[c[0], c[1]] for c in sorted(cells)]

    # ------------------------------------------------------------------ #
    def act(self, obs: Observation) -> Action:
        pos = np.array([obs.pose.x, obs.pose.y])
        if self.retreat:                        # 记录走过的轨迹；倒退时把退过的点去掉
            if self._backing:
                # 退回来的线和去时的不完全重合：先截到离当前位置最近的那个点，再去掉已经退过的点
                tr = np.array(self._trail)
                k = int(np.argmin(np.hypot(tr[:, 0] - pos[0], tr[:, 1] - pos[1])))
                del self._trail[k + 1:]
                while len(self._trail) > 1 and np.hypot(*(self._trail[-1] - pos)) < 0.25:
                    self._trail.pop()
            elif np.hypot(*(self._trail[-1] - pos)) > 0.1:
                self._trail.append(pos.copy())
        self._advance(pos)
        if self.active_yield and not self._was_evading and obs.t - self._last_replan >= 1.0:
            off = math.hypot(self.path[self.idx, 0] - pos[0], self.path[self.idx, 1] - pos[1])
            if off > 0.4:                       # 让路之后离原路径远了：从当前位置重新规划
                self._last_replan = obs.t
                self._plan(obs.obstacles, pos, obs.goal, obs.radius, fallback=False, greedy=2.0)
        self._extras, self._nego = None, {}
        carrot = self._pick_carrot(obs, pos)
        if self.use_right_rule:
            carrot = self._right_rule(obs, pos, carrot)
        self._carrot = carrot
        if self.strategy is not None:
            self._negotiate(obs, pos)
        self._was_evading = bool(self._nego.get("evade"))
        self._backing = bool(self._nego.get("retreat"))
        if not self._backing:
            self._back_path = None
        if not self.retreat:
            return super().act(obs)
        turn = self._turn_around(obs, pos, 0.5 if self._backing else math.pi / 2)
        if turn is not None:
            return turn
        # 车已经贴在安全余量边上或以内（让路、被挤时可能发生）：DWA 只接受全程离障碍超过余量的轨迹，
        # 这时往前走的轨迹可能全都差一点点不合格，车会原地转个不停。这一步把余量临时降到
        # "当前净空减 1 cm"（最低 1 cm），也就是允许"不比现在更近多少"的轨迹，让车能脱出来。
        # DWA 核心不改（单车实验用的是它）。
        gap = float(obs.obstacles.distance(pos[None, :])[0]) - obs.radius
        for nb in obs.neighbors:
            gap = min(gap, math.hypot(nb.pose.x - pos[0], nb.pose.y - pos[1]) - nb.radius - obs.radius)
        if gap >= self.safety_margin + 0.03:
            return super().act(obs)
        sm = self.safety_margin
        self.safety_margin = max(0.01, min(sm, gap - 0.01))
        try:
            return super().act(obs)
        finally:
            self.safety_margin = sm

    def _turn_around(self, obs: Observation, pos: np.ndarray, max_err: float) -> Action | None:
        """先对准再走：前视点方向和车头差超过 max_err 时，先直线刹车，再原地转向；
        差得不多时返回 None，交给 DWA。倒退时 max_err = 0.5 rad，平时 = 90°。

        DWA 的速度窗口每步只能减速 max_accel·dt，两秒的预测里看不到"停下掉头"的好处，
        而且速度项权重比朝向项大：原样交给 DWA 的话，倒退时车会继续往前冲到对面被堵住；
        让路之后斜着靠近门口时会全速绕圈，转弯半径不够进不了门。差速车常用的做法
        （例如 Nav2 的 rotation shim）就是朝向差太多时先原地转到大致对准。
        原地转向不移动，对圆形车总是安全的；直线刹车要先检查刹车距离内没有障碍和别的车，
        否则还是交给 DWA（它会检查碰撞）。加速度限制和 DWA 用的一样。
        """
        err = _wrap(math.atan2(self._carrot[1] - pos[1], self._carrot[0] - pos[0]) - obs.pose.theta)
        if abs(err) < max_err:
            return None
        v, w = obs.velocity
        if v > 0.05:                                    # 先刹车
            reach = v * v / (2 * self.max_accel) + v * self.dt + 0.1
            s = np.linspace(0.0, reach, 8)
            line = pos[None, :] + s[:, None] * np.array([math.cos(obs.pose.theta), math.sin(obs.pose.theta)])
            if obs.obstacles.distance(line).min() <= obs.radius + self.safety_margin:
                return None
            for nb in obs.neighbors:
                if np.hypot(line[:, 0] - nb.pose.x, line[:, 1] - nb.pose.y).min() <= obs.radius + nb.radius + self.safety_margin + 0.1:
                    return None
            return Action(max(0.0, v - self.max_accel * self.dt), 0.0)
        w_goal = math.copysign(min(W_MAX, 2.0 * abs(err)), err)
        step = self.max_dyaw * self.dt
        return Action(0.0, float(np.clip(w_goal, w - step, w + step)))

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


class PriorityIdDWA2(PriorityIdDWA):
    """固定优先级 + 预约延伸 + 主动让路。"""

    name = "mr_prio_id2"
    extend_narrow = True
    active_yield = True


class PriorityDistDWA2(PriorityDistDWA):
    """距离优先 + 预约延伸 + 主动让路。"""

    name = "mr_prio_dist2"
    extend_narrow = True
    active_yield = True


class FcfsDWA2(FcfsDWA):
    """先到先得（取号）+ 预约延伸 + 主动让路。"""

    name = "mr_fcfs2"
    extend_narrow = True
    active_yield = True


class FcfsExtDWA(FcfsDWA):
    """对照组：先到先得（取号）+ 只有预约延伸。"""

    name = "mr_fcfs_ext"
    extend_narrow = True


class FcfsYieldDWA(FcfsDWA):
    """对照组：先到先得（取号）+ 只有主动让路。"""

    name = "mr_fcfs_yield"
    active_yield = True


class PriorityIdDWA3(PriorityIdDWA2):
    """固定优先级 + 预约延伸 + 主动让路 + 倒退让路和退路广播。"""

    name = "mr_prio_id3"
    retreat = True


class FcfsDWA3(FcfsDWA2):
    """先到先得（取号）+ 预约延伸 + 主动让路 + 倒退让路和退路广播。"""

    name = "mr_fcfs3"
    retreat = True


MULTI_CONTROLLERS = (
    PathDWA, RightRuleDWA, PriorityIdDWA, PriorityDistDWA, FcfsDWA, FcfsCellDWA, FcfsNoLockDWA,
    PriorityIdDWA2, PriorityDistDWA2, FcfsDWA2, FcfsExtDWA, FcfsYieldDWA,
    PriorityIdDWA3, FcfsDWA3,
)
