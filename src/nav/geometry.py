"""ObstacleMap：静态障碍的距离查询（任务书 5.2）。

障碍用"形状描述"列表表示，每个是一个 dict：

    {"kind": "circle",     "center": [x, y], "radius": r}
    {"kind": "polygon",    "vertices": [[x, y], ...]}          # 实心多边形，世界坐标
    {"kind": "linestring", "vertices": [[x, y], ...]}          # 折线（没有厚度），世界坐标
    {"kind": "rectangle",  "center": [x, y], "length": l, "width": w, "theta": th}
        # 只是输入时的简写，进入 ObstacleMap 后会变成 polygon

可选键 "boundary": True 表示这是场地边界墙。

圆用解析公式算（精确的圆，不是多边形近似），多边形和折线交给 shapely 2.x 的向量化函数。
"""
from __future__ import annotations

import math
from typing import Any, Sequence

import numpy as np
import shapely
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import nearest_points as _shp_nearest_points


def rectangle_vertices(center: Sequence[float], length: float, width: float, theta: float = 0.0) -> list[list[float]]:
    """矩形四个顶点（逆时针）。length 沿局部 x 轴，width 沿局部 y 轴，绕中心转 theta。"""
    cx, cy = float(center[0]), float(center[1])
    c, s = math.cos(theta), math.sin(theta)
    out = []
    for lx, ly in ((-length / 2, -width / 2), (length / 2, -width / 2), (length / 2, width / 2), (-length / 2, width / 2)):
        out.append([cx + c * lx - s * ly, cy + s * lx + c * ly])
    return out


def boundary_shape(bounds: Sequence[float]) -> dict:
    """四面边界墙：一条闭合折线。"""
    xmin, ymin, xmax, ymax = (float(b) for b in bounds)
    return {
        "kind": "linestring",
        "vertices": [[xmin, ymin], [xmax, ymin], [xmax, ymax], [xmin, ymax], [xmin, ymin]],
        "boundary": True,
    }


def normalize_shape(shape: dict) -> dict:
    """把输入的形状描述整理成统一格式：kind / center / radius / vertices / boundary。"""
    kind = shape["kind"]
    boundary = bool(shape.get("boundary", False))
    if kind == "circle":
        radius = float(shape["radius"])
        if radius <= 0:
            raise ValueError(f"圆半径必须为正：{shape}")
        return {
            "kind": "circle",
            "center": [float(shape["center"][0]), float(shape["center"][1])],
            "radius": radius,
            "vertices": None,
            "boundary": boundary,
        }
    if kind == "rectangle":
        verts = rectangle_vertices(shape["center"], float(shape["length"]), float(shape["width"]), float(shape.get("theta", 0.0)))
        kind = "polygon"
    elif kind in ("polygon", "linestring"):
        verts = [[float(p[0]), float(p[1])] for p in shape["vertices"]]
    else:
        raise ValueError(f"不支持的障碍类型 kind={kind!r}，只支持 circle / rectangle / polygon / linestring")
    min_pts = 3 if kind == "polygon" else 2
    if len(verts) < min_pts:
        raise ValueError(f"{kind} 至少需要 {min_pts} 个顶点：{shape}")
    arr = np.asarray(verts, dtype=float)
    center = arr.mean(axis=0) if kind == "linestring" else np.asarray(Polygon(verts).centroid.coords[0])
    return {
        "kind": kind,
        "center": [float(center[0]), float(center[1])],
        "radius": None,
        "vertices": verts,
        "boundary": boundary,
    }


class ObstacleMap:
    """静态障碍集合。构建一次，整个回合复用。

    属性
    ----
    shapes : list[dict]
        每个障碍的描述：kind（circle / polygon / linestring）、center、radius（仅圆）、
        vertices（仅多边形和折线）、boundary（是否是边界墙）。
    bounds : tuple[float, float, float, float]
        场地边界 (xmin, ymin, xmax, ymax)。
    """

    def __init__(self, shapes: Sequence[dict], bounds: Sequence[float]):
        self.shapes: list[dict] = [normalize_shape(s) for s in shapes]
        self.bounds: tuple[float, float, float, float] = tuple(float(b) for b in bounds)  # type: ignore[assignment]

        circles = [s for s in self.shapes if s["kind"] == "circle"]
        self._circle_centers = np.array([s["center"] for s in circles], dtype=float).reshape(-1, 2)
        self._circle_radii = np.array([s["radius"] for s in circles], dtype=float)

        self._geoms: list[Any] = []
        for s in self.shapes:
            if s["kind"] == "polygon":
                g = Polygon(s["vertices"])
                if not g.is_valid:
                    raise ValueError(f"多边形自相交或退化：{s['vertices']}")
                self._geoms.append(g)
            elif s["kind"] == "linestring":
                self._geoms.append(LineString(s["vertices"]))
        # 把所有非圆障碍并成一个几何体，distance 只需一次向量化调用
        self._union = shapely.union_all(self._geoms) if self._geoms else None
        if self._union is not None:
            shapely.prepare(self._union)

    # ------------------------------------------------------------------ #
    def __len__(self) -> int:
        return len(self.shapes)

    def __repr__(self) -> str:
        return f"ObstacleMap(n={len(self.shapes)}, bounds={self.bounds})"

    # ------------------------------------------------------------------ #
    def distance(self, points: np.ndarray) -> np.ndarray:
        """每个点到最近障碍表面的距离。

        参数：points，形状 [N, 2]（单个点 [2] 也可以）。
        返回：形状 [N] 的数组。点在实心障碍（圆、多边形）内部时为 0；
        没有任何障碍时为 +inf。
        """
        pts = np.asarray(points, dtype=float).reshape(-1, 2)
        out = np.full(len(pts), np.inf)
        if len(pts) == 0:
            return out
        if len(self._circle_radii):
            diff = pts[:, None, :] - self._circle_centers[None, :, :]
            d = np.hypot(diff[..., 0], diff[..., 1]) - self._circle_radii[None, :]
            out = np.minimum(out, np.maximum(d.min(axis=1), 0.0))
        if self._union is not None:
            out = np.minimum(out, shapely.distance(shapely.points(pts), self._union))
        return out

    def nearest_points(self, p: Sequence[float]) -> tuple[np.ndarray, float]:
        """离 p 最近的障碍表面点及距离。

        返回 (坐标[2], 距离)。p 在实心障碍内部时返回 (p 本身, 0.0)。没有障碍时抛 ValueError。
        """
        pts, dists = self.nearest_points_all(p)
        if len(dists) == 0:
            raise ValueError("ObstacleMap 是空的，没有最近点")
        i = int(np.argmin(dists))
        return pts[i].copy(), float(dists[i])

    def nearest_points_all(self, p: Sequence[float]) -> tuple[np.ndarray, np.ndarray]:
        """p 到**每一个**障碍的最近点和距离，顺序与 shapes 一致。

        返回 (坐标[M, 2], 距离[M])。APF 对影响范围内的每个障碍分别算斥力时用这个。
        """
        px, py = float(p[0]), float(p[1])
        pt = Point(px, py)
        pts = np.zeros((len(self.shapes), 2))
        dists = np.zeros(len(self.shapes))
        gi = 0
        for i, s in enumerate(self.shapes):
            if s["kind"] == "circle":
                cx, cy = s["center"]
                d = math.hypot(px - cx, py - cy)
                if d <= s["radius"]:            # 在圆内
                    pts[i] = (px, py)
                    dists[i] = 0.0
                else:
                    k = s["radius"] / d
                    pts[i] = (cx + (px - cx) * k, cy + (py - cy) * k)
                    dists[i] = d - s["radius"]
            else:
                g = self._geoms[gi]
                gi += 1
                q = _shp_nearest_points(g, pt)[0]
                pts[i] = (q.x, q.y)
                dists[i] = g.distance(pt)
        return pts, dists

    # ------------------------------------------------------------------ #
    @classmethod
    def from_irsim(cls, env: Any) -> "ObstacleMap":
        """从已创建的 IR-SIM 环境读取静态障碍（`.geometry` 是世界坐标系下的 shapely 几何体）。

        正式流程里障碍来自 scene_io 对 YAML 的解析；这个方法用来和 IR-SIM 做一致性核对。
        """
        shapes: list[dict] = []
        for obj in env.obstacle_list:
            g = obj.geometry
            if obj.shape == "circle":
                shapes.append({"kind": "circle", "center": [float(obj.state[0, 0]), float(obj.state[1, 0])], "radius": float(obj.radius)})
            elif g.geom_type == "Polygon":
                shapes.append({"kind": "polygon", "vertices": [list(c) for c in g.exterior.coords[:-1]]})
            elif g.geom_type == "LineString":
                shapes.append({"kind": "linestring", "vertices": [list(c) for c in g.coords]})
            else:
                raise ValueError(f"不支持的 IR-SIM 障碍：{obj.name} shape={obj.shape} geom={g.geom_type}")
        world = env._world
        ox, oy = float(world.offset[0]), float(world.offset[1])
        bounds = (ox, oy, ox + float(world.width), oy + float(world.height))
        return cls(shapes, bounds)

    def to_shapely(self) -> list[Any]:
        """每个障碍对应的 shapely 几何体（圆用 buffer 近似），画图和核对时用。"""
        out, gi = [], 0
        for s in self.shapes:
            if s["kind"] == "circle":
                out.append(Point(*s["center"]).buffer(s["radius"], quad_segs=32))
            else:
                out.append(self._geoms[gi])
                gi += 1
        return out
