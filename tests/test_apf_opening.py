"""门洞私有几何工具的确定性测试。"""
from __future__ import annotations

import numpy as np
import pytest

from nav.controllers.apf_opening import find_portal
from nav.controllers.registry import load_method_params
from nav.geometry import ObstacleMap
from nav.types import Observation, Pose


def observation(position, goal, obstacles):
    return Observation(
        t=0.0,
        robot_id=0,
        pose=Pose(position[0], position[1], 0.0),
        velocity=(0.0, 0.0),
        goal=goal,
        radius=0.2,
        obstacles=ObstacleMap(obstacles, (0.0, 0.0, 20.0, 20.0)),
        neighbors=(),
    )


def test_horizontal_and_vertical_walls_use_wall_frame():
    params = load_method_params("apf_escape")
    horizontal = [
        {"kind": "rectangle", "center": [3.75, 6.0], "length": 7.5, "width": 0.3},
        {"kind": "rectangle", "center": [14.15, 6.0], "length": 11.7, "width": 0.3},
    ]
    obs = observation((4.0, 4.5), (4.0, 10.0), horizontal)
    portal = find_portal(obs, np.array([4.0, 4.5]), np.array([4.0, 10.0]), params)
    assert portal is not None
    np.testing.assert_allclose(portal.center, [7.9, 5.85])
    np.testing.assert_allclose(portal.pre, [7.9, 5.05])
    np.testing.assert_allclose(portal.post, [7.9, 6.95])
    assert portal.width == pytest.approx(0.8)

    vertical = [
        {"kind": "rectangle", "center": [6.0, 3.75], "length": 0.3, "width": 7.5},
        {"kind": "rectangle", "center": [6.0, 14.15], "length": 0.3, "width": 11.7},
    ]
    obs = observation((4.5, 4.0), (10.0, 4.0), vertical)
    portal = find_portal(obs, np.array([4.5, 4.0]), np.array([10.0, 4.0]), params)
    assert portal is not None
    np.testing.assert_allclose(portal.center, [5.85, 7.9])
    np.testing.assert_allclose(portal.pre, [5.05, 7.9])
    np.testing.assert_allclose(portal.post, [6.95, 7.9])


def test_deep_portal_guides_are_outside_full_jamb_extent():
    params = load_method_params("apf_escape")
    obstacles = [
        {"kind": "rectangle", "center": [2.365, 10.2], "length": 4.73, "width": 0.314},
        {"kind": "rectangle", "center": [12.854, 10.2], "length": 14.292, "width": 0.314},
        {"kind": "rectangle", "center": [4.573, 10.2], "length": 0.314, "width": 3.7},
        {"kind": "rectangle", "center": [5.865, 10.2], "length": 0.314, "width": 3.7},
    ]
    position = np.array([11.639, 12.93])
    goal = np.array([17.147, 2.867])
    obs = observation(position, goal, obstacles)
    portal = find_portal(obs, position, goal, params)
    assert portal is not None
    np.testing.assert_allclose(portal.pre, [5.219, 12.85], atol=1e-6)
    np.testing.assert_allclose(portal.post, [5.219, 7.55], atol=1e-6)
    assert portal.pre[1] > 12.05
    assert portal.post[1] < 8.35
    assert find_portal(obs, position, goal, params, {portal.key}) is None


def test_unpassable_and_non_wall_obstacles_do_not_create_portal():
    params = load_method_params("apf_escape")
    narrow = [
        {"kind": "rectangle", "center": [3.875, 6.0], "length": 7.75, "width": 0.3},
        {"kind": "rectangle", "center": [14.125, 6.0], "length": 11.75, "width": 0.3},
    ]
    obs = observation((4.0, 4.5), (4.0, 10.0), narrow)
    assert find_portal(obs, np.array([4.0, 4.5]), np.array([4.0, 10.0]), params) is None

    circle = [{"kind": "circle", "center": [6.0, 4.5], "radius": 0.5}]
    obs = observation((4.0, 4.5), (10.0, 4.5), circle)
    assert find_portal(obs, np.array([4.0, 4.5]), np.array([10.0, 4.5]), params) is None

    rectangle = [{"kind": "rectangle", "center": [6.0, 4.5], "length": 0.8, "width": 0.8}]
    obs = observation((4.0, 4.5), (10.0, 4.5), rectangle)
    assert find_portal(obs, np.array([4.0, 4.5]), np.array([10.0, 4.5]), params) is None
