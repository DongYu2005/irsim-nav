"""方法名 → 控制器类。新增方法（包括改进版）在这里注册一行。"""
from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

from nav.controllers.apf import APFController
from nav.controllers.apf_escape import APFEscapeController
from nav.controllers.base import Controller
from nav.controllers.dwa import DWAController
from nav.controllers.goal_seeker import GoalSeeker
from nav.multi.controllers import MULTI_CONTROLLERS

REGISTRY: dict[str, type[Controller]] = {
    GoalSeeker.name: GoalSeeker,
    DWAController.name: DWAController,
    APFController.name: APFController,
    APFEscapeController.name: APFEscapeController,
    **{c.name: c for c in MULTI_CONTROLLERS},      # 多车扩展：mr_naive / mr_right / mr_prio_id / mr_fcfs / mr_prio_dist
}


def get_controller_class(name: str) -> type[Controller]:
    try:
        return REGISTRY[name]
    except KeyError:
        raise KeyError(f"未注册的方法 {name!r}，已注册：{sorted(REGISTRY)}") from None


def load_method_params(
    name: str,
    params_file: Path | str | None = None,
    overrides: dict[str, Any] | None = None,
    root: Path | None = None,
) -> dict[str, Any]:
    """读出一个方法的参数 dict。

    - params_file 给了就读它（相对路径相对仓库根目录）；
    - 没给时，如果存在 configs/methods/<name>_default.yaml 就读它，否则为空；
    - overrides 里的键值最后覆盖上去（参数实验用）。
    """
    from nav.scene_io import repo_root

    root = root or repo_root()
    if params_file is not None:
        path = Path(params_file)
        path = path if path.is_absolute() else root / path
        if not path.is_file():
            raise FileNotFoundError(f"找不到参数文件 {path}")
    else:
        path = root / "configs" / "methods" / f"{name}_default.yaml"
        if not path.is_file():      # 一族方法共用一份参数文件时，由类属性 default_params_file 指明
            alt = getattr(REGISTRY.get(name), "default_params_file", None)
            if alt:
                path = root / alt
    params: dict[str, Any] = {}
    if path.is_file():
        with path.open("r", encoding="utf-8") as f:
            params = yaml.safe_load(f) or {}
        if not isinstance(params, dict):
            raise ValueError(f"{path} 的内容应该是一个参数字典")
    params.update(overrides or {})
    return params


def make_controller(name: str, params: dict[str, Any] | None = None) -> Controller:
    """按名字创建一个控制器实例。多车时每辆车调用一次，得到互相独立的实例。"""
    return get_controller_class(name)(**(params or {}))
