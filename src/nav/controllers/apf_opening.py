"""APF 窄通道门洞的私有确定性几何工具。"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from nav.types import Observation


@dataclass(frozen=True)
class PortalTarget:
    key: tuple[float, float, float, float]
    center: np.ndarray
    tangent: np.ndarray
    normal: np.ndarray
    pre: np.ndarray
    post: np.ndarray
    width: float


def _cross(a: np.ndarray, b: np.ndarray) -> float:
    return float(a[0] * b[1] - a[1] * b[0])


def _segments(obs: Observation) -> list[tuple[np.ndarray, np.ndarray]]:
    segments = []
    for shape in obs.obstacles.shapes:
        vertices = shape.get("vertices")
        if not vertices:
            continue
        points = [np.asarray(p, dtype=float) for p in vertices]
        pairs = zip(points, points[1:] + points[:1]) if shape["kind"] == "polygon" else zip(points, points[1:])
        for a, b in pairs:
            if float(np.linalg.norm(b - a)) > 1e-12:
                segments.append((a, b))
    return segments


def _ray_segment(origin: np.ndarray, delta: np.ndarray, a: np.ndarray, b: np.ndarray) -> tuple[float, float] | None:
    edge = b - a
    denominator = _cross(delta, edge)
    if abs(denominator) <= 1e-12:
        return None
    offset = a - origin
    ray_t = _cross(offset, edge) / denominator
    edge_t = _cross(offset, delta) / denominator
    if 1e-9 < ray_t and -1e-9 <= edge_t <= 1.0 + 1e-9:
        return ray_t, edge_t
    return None


def _ray_circle(origin: np.ndarray, delta: np.ndarray, center: np.ndarray, radius: float) -> float | None:
    offset = origin - center
    a = float(np.dot(delta, delta))
    b = 2.0 * float(np.dot(delta, offset))
    c = float(np.dot(offset, offset)) - radius * radius
    discriminant = b * b - 4.0 * a * c
    if a <= 1e-12 or discriminant < 0.0:
        return None
    root = np.sqrt(discriminant)
    roots = sorted(((-b - root) / (2.0 * a), (-b + root) / (2.0 * a)))
    return next((t for t in roots if t > 1e-9), None)


def ray_distance(obs: Observation, origin: np.ndarray, direction: np.ndarray, max_distance: float) -> float:
    direction = np.asarray(direction, dtype=float)
    norm = float(np.linalg.norm(direction))
    if norm <= 1e-12:
        return np.inf
    delta = direction / norm
    nearest = max_distance
    for a, b in _segments(obs):
        hit = _ray_segment(origin, delta, a, b)
        if hit is not None:
            nearest = min(nearest, hit[0])
    for shape in obs.obstacles.shapes:
        if shape["kind"] != "circle":
            continue
        hit = _ray_circle(origin, delta, np.asarray(shape["center"], dtype=float), float(shape["radius"]))
        if hit is not None:
            nearest = min(nearest, hit)
    return nearest if nearest < max_distance else np.inf


def find_portal(obs: Observation, position: np.ndarray, goal: np.ndarray, params: dict, excluded_keys=frozenset()) -> PortalTarget | None:
    delta = goal - position
    goal_distance = float(np.linalg.norm(delta))
    if goal_distance <= 1e-12:
        return None

    best = None
    best_t = np.inf
    for a, b in _segments(obs):
        hit = _ray_segment(position, delta, a, b)
        if hit is not None and hit[0] <= 1.0 and hit[0] < best_t:
            best_t = hit[0]
            best = (a, b)
    if best is None or best_t * goal_distance > params["portal_detect_range"]:
        return None

    for shape in obs.obstacles.shapes:
        if shape["kind"] != "circle":
            continue
        hit = _ray_circle(position, delta, np.asarray(shape["center"], dtype=float), float(shape["radius"]))
        if hit is not None and hit < best_t:
            return None

    hit_point = position + best_t * delta
    edge = best[1] - best[0]
    tangent = edge / float(np.linalg.norm(edge))
    normal = np.array([-tangent[1], tangent[0]])
    if float(np.dot(normal, position - hit_point)) < 0.0:
        normal = -normal
    # 目标必须位于墙面另一侧，否则无需寻找穿越门洞。
    if float(np.dot(normal, goal - hit_point)) >= 0.0:
        return None

    parallel = abs(np.cos(np.deg2rad(float(params["portal_wall_angle"]))))
    intervals = []
    for a, b in _segments(obs):
        direction = b - a
        length = float(np.linalg.norm(direction))
        if abs(float(np.dot(direction / length, tangent))) < parallel:
            continue
        if abs(_cross(tangent, a - hit_point)) > params["portal_line_tol"]:
            continue
        if abs(_cross(tangent, b - hit_point)) > params["portal_line_tol"]:
            continue
        sa, sb = float(np.dot(a - hit_point, tangent)), float(np.dot(b - hit_point, tangent))
        intervals.append((min(sa, sb), max(sa, sb)))
    if not intervals:
        return None

    intervals.sort()
    merged = [list(intervals[0])]
    for start, end in intervals[1:]:
        if start <= merged[-1][1] + 0.05:
            merged[-1][1] = max(merged[-1][1], end)
        else:
            merged.append([start, end])
    if merged[-1][1] - merged[0][0] < params["portal_wall_min_span"]:
        return None

    candidates = []
    for left, right in zip(merged, merged[1:]):
        width = right[0] - left[1]
        if not params["portal_width_min"] <= width <= params["portal_width_max"]:
            continue
        center = hit_point + (left[1] + right[0]) * 0.5 * tangent
        gap_edges = (left[1], right[0])
        depth_values = []
        perpendicular = abs(np.sin(np.deg2rad(float(params["portal_wall_angle"]))))
        for a, b in _segments(obs):
            direction = b - a
            length = float(np.linalg.norm(direction))
            if abs(float(np.dot(direction / length, tangent))) > perpendicular:
                continue
            sa, sb = float(np.dot(a - hit_point, tangent)), float(np.dot(b - hit_point, tangent))
            if min(min(abs(sa - edge), abs(sb - edge)) for edge in gap_edges) > params["portal_jamb_tol"]:
                continue
            depth_values.extend((float(np.dot(a - hit_point, normal)), float(np.dot(b - hit_point, normal))))
        near = max([0.0, *depth_values])
        far = min([0.0, *depth_values])
        # 前后引导点必须超出整个门柱深度，而不是仅离开薄墙中心线。
        pre = center + (near + float(params["portal_pre_distance"])) * normal
        post = center + (far - float(params["portal_post_distance"])) * normal
        left_point = hit_point + left[1] * tangent
        right_point = hit_point + right[0] * tangent
        endpoints = sorted((tuple(np.round(left_point, 6)), tuple(np.round(right_point, 6))))
        key = (*endpoints[0], *endpoints[1])
        if key in excluded_keys:
            continue
        samples = np.linspace(pre, post, int(params["portal_samples"]))
        approach = np.linspace(position, pre, int(params["portal_samples"]))
        clearances = obs.obstacles.distance(np.vstack(([pre, post], samples, approach))) - obs.radius
        if not np.all(clearances > params["portal_clearance"]):
            continue
        score = float(np.linalg.norm(pre - position)) + float(params["portal_goal_weight"]) * float(np.linalg.norm(post - goal))
        candidates.append((score, float(np.dot(center - hit_point, tangent)), key, center, pre, post, width))
    if not candidates:
        return None
    _, _, key, center, pre, post, width = min(candidates, key=lambda item: (item[0], item[1]))
    return PortalTarget(key, center, tangent, normal, pre, post, width)
