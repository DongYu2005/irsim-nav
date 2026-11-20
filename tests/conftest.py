"""测试公共设置。IR-SIM 一律 headless，matplotlib 后端固定为 Agg（CI 上没有显示器）。"""
from __future__ import annotations

import os

os.environ.setdefault("MPLBACKEND", "Agg")

from pathlib import Path  # noqa: E402

import pytest  # noqa: E402

from nav.controllers.base import Controller  # noqa: E402
from nav.controllers.registry import REGISTRY  # noqa: E402
from nav.scene_io import load_scene, make_world_yaml, write_scene  # noqa: E402
from nav.types import Action  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
SAMPLE_DIR = ROOT / "scenes" / "sample"
SINGLE_SAMPLES = ("random_demo", "u_shape_demo", "narrow_demo")
MULTI_SAMPLES = ("multi_door_swap", "multi_circle4")


@pytest.fixture
def root() -> Path:
    return ROOT


@pytest.fixture
def make_scene(tmp_path):
    """在临时目录里造一个场景，返回 SceneInfo。"""

    def _make(scene_id, obstacles, robots, scene_type=None, split="sample"):
        world = make_world_yaml(obstacles, robots)
        scene_type = scene_type or ("multi" if len(robots) > 1 else "random")
        path = write_scene(tmp_path / "scenes", scene_id, world, scene_type=scene_type, split=split, seed=0, preview=False)
        return load_scene(path)

    return _make


class ConstantController(Controller):
    """每步输出同一个动作（可以超出约束范围），测试裁剪和超时用。"""

    name = "_constant"

    def __init__(self, v: float = 0.0, w: float = 0.0):
        super().__init__(v=v, w=w)

    def act(self, obs):
        return Action(self.params["v"], self.params["w"])


class RaisingController(Controller):
    """一调用就报错，测试"一个回合出错不中断整批实验"。"""

    name = "_raising"

    def act(self, obs):
        raise RuntimeError("boom（测试用的故意报错）")


@pytest.fixture
def test_controllers(monkeypatch):
    """把测试用的控制器临时注册进 REGISTRY（只在当前进程有效）。"""
    monkeypatch.setitem(REGISTRY, ConstantController.name, ConstantController)
    monkeypatch.setitem(REGISTRY, RaisingController.name, RaisingController)
    return REGISTRY
