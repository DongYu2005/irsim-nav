"""控制器抽象基类（任务书 5.3）。接口合同的一部分，改动前先商量。"""
from __future__ import annotations

from abc import ABC, abstractmethod
from typing import TYPE_CHECKING

from nav.types import Action, Observation

if TYPE_CHECKING:
    from nav.types import SceneInfo


class Controller(ABC):
    """所有导航方法的统一接口。

    多车场景里**每辆车一个独立的控制器实例**，实例之间不共享内存，只能通过 message() 交流。

    公平性约束：控制器只能通过 `obs` 获取信息。不允许直接访问 IR-SIM 的 env，
    也不允许看其他车的目标点，除非这个信息是对方通过 message 广播出来的。
    """

    name: str = "base"

    def __init__(self, **params):
        self.params = params            # 所有参数都从这里传入，CSV 会把它序列化成 JSON 记录下来

    def reset(self, scene: "SceneInfo", robot_id: int) -> None:
        """每个回合开始时调用一次。只能使用 scene.robots[robot_id] 和静态信息（障碍、边界）。"""

    @abstractmethod
    def act(self, obs: Observation) -> Action:
        """必须是确定性的：同样的输入给出同样的输出。不允许读取 obs 以外的环境信息。"""

    def message(self) -> dict:
        """多车协商用：本步结束后向邻居广播的消息，下一步出现在邻居的 obs.neighbors[*].message 里。"""
        return {}

    def debug(self) -> dict:
        """可选：本步的调试量，会写进轨迹文件。例如 DWA 选中的代价、是否进入卡死状态。"""
        return {}
