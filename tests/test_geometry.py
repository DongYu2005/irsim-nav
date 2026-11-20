"""ObstacleMap：圆、矩形、线段障碍的距离计算；点在障碍内部时距离为 0。"""
from __future__ import annotations

import math

import numpy as np
import pytest

from nav.geometry import ObstacleMap, boundary_shape, rectangle_vertices

BOUNDS = (0.0, 0.0, 20.0, 20.0)


def omap(*shapes):
    return ObstacleMap(list(shapes), BOUNDS)


def test_circle_distance():
    m = omap({"kind": "circle", "center": [5.0, 5.0], "radius": 1.0})
    pts = np.array([[8.0, 5.0], [5.0, 9.0], [5.0, 5.0], [5.5, 5.0], [6.0, 5.0], [8.0, 9.0]])
    np.testing.assert_allclose(m.distance(pts), [2.0, 3.0, 0.0, 0.0, 0.0, 4.0], atol=1e-12)


def test_rectangle_distance():
    # 中心 (10, 10)，沿 x 长 4、沿 y 宽 2：x ∈ [8, 12]，y ∈ [9, 11]
    m = omap({"kind": "rectangle", "center": [10.0, 10.0], "length": 4.0, "width": 2.0, "theta": 0.0})
    pts = np.array([[10.0, 13.0], [14.0, 10.0], [15.0, 15.0], [10.0, 10.0], [11.9, 10.9], [12.0, 10.0]])
    expected = [2.0, 2.0, 5.0, 0.0, 0.0, 0.0]      # (15,15) 到角点 (12,11)：3-4-5
    np.testing.assert_allclose(m.distance(pts), expected, atol=1e-12)


def test_rotated_rectangle():
    # 转 90° 之后 length 沿 y：x ∈ [9, 11]，y ∈ [8, 12]
    m = omap({"kind": "rectangle", "center": [10.0, 10.0], "length": 4.0, "width": 2.0, "theta": math.pi / 2})
    np.testing.assert_allclose(m.distance(np.array([[13.0, 10.0], [10.0, 13.0]])), [2.0, 1.0], atol=1e-9)
    assert m.shapes[0]["kind"] == "polygon" and len(m.shapes[0]["vertices"]) == 4
    np.testing.assert_allclose(m.shapes[0]["center"], [10.0, 10.0], atol=1e-9)


def test_linestring_distance():
    m = omap({"kind": "linestring", "vertices": [[2.0, 2.0], [6.0, 2.0]]})
    pts = np.array([[4.0, 5.0], [4.0, 2.0], [9.0, 6.0], [0.0, 2.0]])
    np.testing.assert_allclose(m.distance(pts), [3.0, 0.0, 5.0, 2.0], atol=1e-12)


def test_boundary_wall():
    m = omap(boundary_shape(BOUNDS))
    assert m.shapes[0]["boundary"] is True
    pts = np.array([[10.0, 10.0], [1.0, 10.0], [10.0, 19.5], [0.0, 3.0]])
    np.testing.assert_allclose(m.distance(pts), [10.0, 1.0, 0.5, 0.0], atol=1e-12)


def test_min_over_mixed_obstacles_and_shapes():
    m = omap(
        {"kind": "circle", "center": [5.0, 5.0], "radius": 1.0},
        {"kind": "polygon", "vertices": rectangle_vertices([10.0, 5.0], 2.0, 2.0)},
        boundary_shape(BOUNDS),
    )
    pts = np.array([[7.0, 5.0], [8.5, 5.0], [5.0, 0.5]])
    np.testing.assert_allclose(m.distance(pts), [1.0, 0.5, 0.5], atol=1e-12)
    # 单个点（形状 [2]）也可以；输出形状始终是 [N]
    assert m.distance(np.array([7.0, 5.0])).shape == (1,)
    assert m.distance(np.zeros((0, 2))).shape == (0,)
    assert len(m) == 3 and [s["kind"] for s in m.shapes] == ["circle", "polygon", "linestring"]
    assert m.bounds == BOUNDS


def test_empty_map_is_inf():
    assert np.isinf(ObstacleMap([], BOUNDS).distance(np.array([[1.0, 1.0]]))).all()


def test_nearest_points():
    m = omap(
        {"kind": "circle", "center": [5.0, 5.0], "radius": 1.0},
        {"kind": "linestring", "vertices": [[0.0, 10.0], [20.0, 10.0]]},
    )
    p, d = m.nearest_points([8.0, 5.0])
    np.testing.assert_allclose(p, [6.0, 5.0], atol=1e-12)
    assert d == pytest.approx(2.0)
    p, d = m.nearest_points([5.0, 9.0])              # 离线段更近
    np.testing.assert_allclose(p, [5.0, 10.0], atol=1e-12)
    assert d == pytest.approx(1.0)
    p, d = m.nearest_points([5.2, 5.1])              # 在圆内：返回自身，距离 0
    np.testing.assert_allclose(p, [5.2, 5.1])
    assert d == 0.0

    pts, dists = m.nearest_points_all([8.0, 5.0])
    assert pts.shape == (2, 2) and dists.shape == (2,)
    np.testing.assert_allclose(dists, [2.0, 5.0], atol=1e-12)
    # nearest_points 与 distance 一致
    q = np.array([[3.3, 7.7]])
    assert m.nearest_points(q[0])[1] == pytest.approx(float(m.distance(q)[0]))


def test_invalid_shapes_rejected():
    with pytest.raises(ValueError):
        omap({"kind": "hexagon", "vertices": []})
    with pytest.raises(ValueError):
        omap({"kind": "circle", "center": [1, 1], "radius": 0})
    with pytest.raises(ValueError):
        omap({"kind": "polygon", "vertices": [[0, 0], [1, 1]]})
