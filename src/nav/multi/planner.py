"""栅格 A* 全局路径规划（多车扩展用）。

每辆车在回合开始时只凭静态障碍规划一条自己的路径，之后由 DWA 沿路径走。
规划时不知道其他车的存在——车与车之间的冲突交给协商层和 DWA 处理。
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from nav.geometry import ObstacleMap

_SQRT2 = math.sqrt(2.0)
_MOVES = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
          (1, 1, _SQRT2), (1, -1, _SQRT2), (-1, 1, _SQRT2), (-1, -1, _SQRT2)]


def _nearest_free(free: np.ndarray, i: int, j: int, reach: int = 6) -> tuple[int, int] | None:
    """(i, j) 本身不可通行时，在周围 reach 格内找最近的可通行格。"""
    nx, ny = free.shape
    i, j = min(max(i, 0), nx - 1), min(max(j, 0), ny - 1)
    if free[i, j]:
        return i, j
    best, best_d = None, math.inf
    for a in range(max(0, i - reach), min(nx, i + reach + 1)):
        for b in range(max(0, j - reach), min(ny, j + reach + 1)):
            if free[a, b]:
                d = (a - i) ** 2 + (b - j) ** 2
                if d < best_d:
                    best, best_d = (a, b), d
    return best


def plan_path(
    obstacles: ObstacleMap,
    start,
    goal,
    radius: float,
    margin: float = 0.1,
    res: float = 0.1,
    prefer: float = 0.5,
    weight: float = 2.0,
    spacing: float = 0.1,
    greedy: float = 1.0,
) -> np.ndarray | None:
    """从 start 到 goal 的一条避开静态障碍的路径。

    参数
    ----
    radius, margin : 车心离障碍表面不到 radius + margin 的栅格点不可通行。
    res            : 栅格分辨率 [m]。
    prefer, weight : 净空（离障碍表面的距离 − radius）小于 prefer 的地方走起来更"贵"，
                     最多贵 (1 + weight) 倍。作用是让路径从门的中间穿过，而不是贴着门框。
    spacing        : 返回的路径点间距 [m]。
    greedy         : 启发项的权重。1.0 是普通 A*；大于 1 时搜索的格子少得多（快），路径可能略长。
                     回合中途重新规划时用 2.0，免得一次规划占掉几百毫秒。

    返回形状 [M, 2] 的路径点（第一个是 start，最后一个是 goal，沿路等间距）；
    找不到路时返回 None。8 连通，对角移动要求两侧的正交邻格都可通行（不抄墙角）。
    确定性：同样的输入给出同样的路径。
    """
    xmin, ymin, xmax, ymax = obstacles.bounds
    nx = int(round((xmax - xmin) / res)) + 1
    ny = int(round((ymax - ymin) / res)) + 1
    gx, gy = np.meshgrid(xmin + res * np.arange(nx), ymin + res * np.arange(ny), indexing="ij")
    clear = obstacles.distance(np.stack([gx.ravel(), gy.ravel()], axis=1)).reshape(nx, ny) - radius
    free = clear >= margin
    cost = 1.0 + weight * np.clip((prefer - clear) / prefer, 0.0, 1.0)

    s = _nearest_free(free, int(round((start[0] - xmin) / res)), int(round((start[1] - ymin) / res)))
    g = _nearest_free(free, int(round((goal[0] - xmin) / res)), int(round((goal[1] - ymin) / res)))
    if s is None or g is None:
        return None

    best = np.full((nx, ny), np.inf)
    parent = np.full((nx, ny, 2), -1, dtype=np.int32)
    best[s] = 0.0
    heap = [(greedy * math.hypot(s[0] - g[0], s[1] - g[1]), 0.0, s[0], s[1])]
    found = False
    while heap:
        _, c, i, j = heapq.heappop(heap)
        if (i, j) == g:
            found = True
            break
        if c > best[i, j]:
            continue
        for di, dj, step in _MOVES:
            a, b = i + di, j + dj
            if not (0 <= a < nx and 0 <= b < ny) or not free[a, b]:
                continue
            if di and dj and not (free[a, j] and free[i, b]):
                continue
            nc = c + step * 0.5 * (cost[i, j] + cost[a, b])
            if nc < best[a, b] - 1e-12:
                best[a, b] = nc
                parent[a, b] = (i, j)
                heapq.heappush(heap, (nc + greedy * math.hypot(a - g[0], b - g[1]), nc, a, b))
    if not found:
        return None

    nodes = []
    i, j = g
    while (i, j) != s:
        nodes.append((xmin + i * res, ymin + j * res))
        i, j = (int(v) for v in parent[i, j])
    nodes.append((xmin + s[0] * res, ymin + s[1] * res))
    nodes.reverse()
    pts = np.array([(float(start[0]), float(start[1])), *nodes, (float(goal[0]), float(goal[1]))])
    return resample(pts, spacing)


def resample(points: np.ndarray, spacing: float) -> np.ndarray:
    """把折线重采样成沿路等间距的点，首尾保留。"""
    points = np.asarray(points, dtype=float)
    seg = np.hypot(*np.diff(points, axis=0).T)
    keep = np.concatenate([[True], seg > 1e-9])
    points, seg = points[keep], seg[seg > 1e-9]
    if len(points) < 2:
        return points.copy()
    s = np.concatenate([[0.0], np.cumsum(seg)])
    n = max(1, int(math.ceil(s[-1] / spacing)))
    q = np.linspace(0.0, s[-1], n + 1)
    return np.stack([np.interp(q, s, points[:, 0]), np.interp(q, s, points[:, 1])], axis=1)
