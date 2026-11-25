"""数据结构与题目常量。接口合同的一部分，改动前先在 Issue 里讨论（见 docs/interface.md）。"""
from __future__ import annotations

from dataclasses import dataclass, fields
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:  # 避免循环 import
    from nav.geometry import ObstacleMap

# --------------------------------------------------------------------------- #
# 题目常量（与 configs/world_template.yaml 一致，scene_io.validate_world 会核对）
# --------------------------------------------------------------------------- #
WORLD_SIZE: float = 20.0      # 场地边长，m
ROBOT_RADIUS: float = 0.2     # 车半径，m
DT: float = 0.1               # 控制周期，s
V_MIN: float = 0.0            # 线速度下限，m/s（不能倒车）
V_MAX: float = 1.0            # 线速度上限，m/s
W_MAX: float = 1.5            # 角速度上限，rad/s，|w| <= W_MAX
GOAL_TOLERANCE: float = 0.3   # 到达判定：与目标中心距离 < 0.3 m
MAX_TIME: float = 120.0       # 默认超时，s

END_REASONS = ("success", "collision", "timeout", "error")
SCENE_TYPES = ("random", "u_shape", "narrow", "multi")
SPLITS = ("tune", "test", "sample")
NEIGHBOR_STATUSES = ("running", "arrived", "collided")


# --------------------------------------------------------------------------- #
# 观测与动作（任务书 5.2）
# --------------------------------------------------------------------------- #
@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    theta: float


@dataclass(frozen=True)
class Action:
    v: float   # m/s
    w: float   # rad/s


@dataclass(frozen=True)
class NeighborInfo:          # 只有多车场景才会出现
    robot_id: int
    pose: Pose
    velocity: tuple[float, float]   # 该车当前的 (v, ω)
    radius: float
    message: dict                   # 该车上一步广播的消息，协商时用；已结束的车是 {}
    status: str = "running"         # running | arrived | collided：该车还在跑 / 已到达停住 / 已撞停


@dataclass(frozen=True)
class Observation:
    t: float                        # 仿真时间，单位 s
    robot_id: int
    pose: Pose
    velocity: tuple[float, float]   # 本车当前的 (v, ω)，即上一步实际执行的速度
    goal: tuple[float, float]
    radius: float                   # 0.2
    obstacles: "ObstacleMap"        # 静态障碍（含边界墙），reset 时构建一次，之后复用
    neighbors: tuple[NeighborInfo, ...]  # 单车时为空；多车时是感知半径内的其他车


# --------------------------------------------------------------------------- #
# 场景
# --------------------------------------------------------------------------- #
@dataclass(frozen=True)
class RobotSpec:
    start: tuple[float, float, float]   # x, y, theta
    goal: tuple[float, float]


@dataclass(frozen=True)
class SceneInfo:
    """一个场景的全部静态信息 = meta.json + 从世界 YAML 解析出的障碍几何。

    传给 Controller.reset(scene, robot_id)。公平性约束：控制器只能使用
    scene.robots[robot_id]（自己的起点和目标）以及静态信息，不能读其他车的目标。
    """

    scene_id: str
    scene_type: str                     # random | u_shape | narrow | multi
    split: str                          # tune | test | sample
    seed: int
    generator: str
    n_robots: int
    robots: tuple[RobotSpec, ...]
    feasible: bool
    astar_length: float | None          # 多车场景或尚未计算时为 None
    notes: str
    yaml_path: Path                     # 世界 YAML 的绝对路径
    bounds: tuple[float, float, float, float]   # xmin, ymin, xmax, ymax
    obstacles: "ObstacleMap"            # 静态障碍（含边界墙）
    robot_radius: float = ROBOT_RADIUS
    step_time: float = DT


# --------------------------------------------------------------------------- #
# CSV 行（任务书 5.5）。字段顺序 = CSV 列顺序，固定不变，tests/test_schema.py 保证。
# --------------------------------------------------------------------------- #
@dataclass
class EpisodeRow:
    exp_name: str
    run_id: str
    episode_id: int
    method: str
    method_params: str                  # JSON 字符串
    scene_id: str
    scene_type: str
    split: str
    seed: int
    n_robots: int
    robot_id: int
    sensing_radius: float | None        # 单车或不限半径时为空
    success: int                        # 0 或 1
    end_reason: str                     # success | collision | timeout | error
    collision_with: str                 # obstacle | robot | 空
    collision_source: str               # irsim | shapely | both | 空
    steps: int
    sim_time: float
    path_length: float
    completion_time: float | None       # 只有成功时才填
    astar_length: float | None
    min_clearance: float | None         # 到静态障碍（含边界墙）的最小距离 − 车半径
    min_robot_clearance: float | None   # 到其他车的最小间距（表面到表面）；单车时为空
    decision_ms_mean: float | None
    decision_ms_p95: float | None
    decision_ms_max: float | None
    n_clipped: int
    traj_file: str                      # 相对 runs.csv 所在目录的路径
    irsim_version: str
    python_version: str
    cpu: str
    git_commit: str
    timestamp: str


CSV_COLUMNS: tuple[str, ...] = tuple(f.name for f in fields(EpisodeRow))

# 轨迹文件（.npz）里的数组名，每步一行（任务书 5.6）
TRAJ_FIELDS: tuple[str, ...] = (
    "t", "x", "y", "theta", "v_cmd", "w_cmd", "v", "w", "decision_ms", "clipped",
)
