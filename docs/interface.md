# 接口约定

> **这是组员之间的合同。** 2026-11-24 定稿（v1）。之后改动必须先开 Issue 跟东格商量，不能直接改。
> 代码里对应的定义在 `src/nav/types.py`、`src/nav/geometry.py`、`src/nav/controllers/base.py`，
> `tests/test_schema.py` 会检查 CSV 列和轨迹字段没有被悄悄改掉。

题目约束（写死在 `src/nav/types.py` 和 `configs/world_template.yaml` 里）：

| 量 | 值 |
|---|---|
| 场地 | 20 m × 20 m，四面有边界墙，出界算碰撞 |
| 小车 | 圆形差速，半径 0.2 m |
| 控制周期 | 0.1 s |
| 动作约束 | 0 ≤ v ≤ 1 m/s，\|ω\| ≤ 1.5 rad/s（不能倒车） |
| 成功 | 与目标中心距离 < 0.3 m，且此前没有碰撞 |
| 终止 | 第一次碰撞，或仿真时间达到 120 s（1200 步） |

各人需要看的章节：

| 谁 | 要看 |
|---|---|
| 津宁（APF、调参、改进） | 第 2、3、4、7 节 |
| 浩文（场景、实验） | 第 1、7 节 |
| 天健（分析、作图） | 第 5、6 节 |

---

## 1. 场景格式

每个场景由两个文件组成，放在同一个目录下：

- `<scene_id>.yaml`：IR-SIM 能直接加载的世界文件；
- `<scene_id>.meta.json`：场景的元信息；
- `<scene_id>.png`：预览图（可选，`write_scene` 默认会生成）。

### 1.1 meta.json

```json
{
  "scene_id": "u_shape_test_003",
  "scene_type": "random | u_shape | narrow | multi",
  "split": "tune | test | sample",
  "seed": 3,
  "generator": "nav.scenes.generator@<git短哈希>",
  "n_robots": 1,
  "robots": [{"start": [1.0, 1.0, 0.0], "goal": [18.0, 18.0]}],
  "feasible": true,
  "astar_length": 27.4,
  "notes": ""
}
```

- `scene_id` 必须和文件名一致，只用 ASCII 字符。
- `robots[i].start` 是 `[x, y, theta]`，`goal` 是 `[x, y]`，顺序就是 `robot_id`。
- `astar_length`：把障碍按"机器人半径 + 安全余量"膨胀后 A\* 路径的长度，分析时用来算"绕远比例"。
  多车场景或还没算时为 `null`。
- `split`：`tune` 只用来调参，`test` 只用来跑主实验，`sample` 是底座自带的样例。

### 1.2 世界 YAML

**不要手写，用 `nav.scene_io` 生成**：

```python
from nav.scene_io import make_world_yaml, write_scene, load_scene

obstacles = [
    {"kind": "circle",     "center": [5, 5], "radius": 0.8},
    {"kind": "rectangle",  "center": [8, 10], "length": 2.0, "width": 1.0, "theta": 0.4},
    {"kind": "polygon",    "vertices": [[14, 4], [16, 4], [15, 6]]},     # 世界坐标
    {"kind": "linestring", "vertices": [[4, 14], [7, 15]]},              # 世界坐标，没有厚度
]
world = make_world_yaml(obstacles, robots=[{"start": [2, 2, 0], "goal": [18, 18]}])
path = write_scene("scenes/tune", "random_tune_001", world,
                   scene_type="random", split="tune", seed=1,
                   generator="nav.scenes.generator@abc1234",
                   feasible=True, astar_length=23.6)
scene = load_scene(path)     # -> SceneInfo，同时校验 YAML、meta、题目约束三者一致
```

- 边界墙由 `make_world_yaml` 自动加，不要自己加。
- 小车的参数（半径、速度范围、到达阈值等）来自 `configs/world_template.yaml`，不能在单个场景里改；
  `load_scene` 发现不一致会直接报错。
- 只支持"逐个写明位置的静态障碍"，不支持 IR-SIM 的 `number` / `distribution` / `behavior` 等写法。
- **世界 YAML 必须是纯 ASCII**（原因见附录 A 第 8 条），中文说明写在 meta.json 的 `notes` 里。

### 1.3 SceneInfo

`load_scene()` 返回的 `SceneInfo`（`src/nav/types.py`）包含 meta.json 的全部字段，外加：

| 字段 | 说明 |
|---|---|
| `yaml_path` | 世界 YAML 的绝对路径 |
| `bounds` | `(xmin, ymin, xmax, ymax)` |
| `obstacles` | `ObstacleMap`，静态障碍（含边界墙） |
| `robot_radius`、`step_time` | 0.2、0.1 |

---

## 2. 观测与动作

```python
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
    velocity: tuple[float, float]   # 本车当前的 (v, ω)，即上一步实际执行的速度；第 0 步是 (0, 0)
    goal: tuple[float, float]
    radius: float                   # 0.2
    obstacles: "ObstacleMap"        # 静态障碍（含边界墙），整个回合是同一个对象
    neighbors: tuple[NeighborInfo, ...]  # 单车时为空；多车时是感知半径内的其他车，按 robot_id 升序
```

### ObstacleMap（`src/nav/geometry.py`）

| 成员 | 说明 |
|---|---|
| `distance(points) -> ndarray[N]` | `points` 形状 `[N, 2]`。每个点到最近障碍**表面**的距离；点在实心障碍（圆、多边形）内部时为 0。向量化的，一次传一批点比循环快得多。 |
| `nearest_points(p) -> (ndarray[2], float)` | 离 `p` 最近的障碍表面点和距离。`p` 在障碍内部时返回 `(p, 0.0)`。 |
| `nearest_points_all(p) -> (ndarray[M, 2], ndarray[M])` | `p` 到**每个**障碍的最近点和距离，顺序与 `shapes` 一致。APF 对每个障碍分别算斥力时用。 |
| `shapes: list[dict]` | 每个障碍的描述：`kind`（`circle` / `polygon` / `linestring`）、`center`、`radius`（仅圆）、`vertices`（仅多边形和折线）、`boundary`（是否是边界墙）。矩形在这里已经变成 `polygon`。 |
| `bounds` | `(xmin, ymin, xmax, ymax)` |

注意：

- 距离是到**车心**的。判断车体会不会碰到，要再减去车半径：`distance(p) - obs.radius`。
- 边界墙是一条闭合折线（`kind="linestring"`，`boundary=True`），已经包含在 `distance` 里。
- 圆用解析公式算，是精确的圆；IR-SIM 内部把圆近似成 64 边形，两者的差别在毫米量级（半径 1 m 的圆约 1.2 mm）。

---

## 3. 控制器基类

```python
class Controller(ABC):
    name: str = "base"

    def __init__(self, **params):
        self.params = params            # 所有参数都从这里传入，CSV 会把它序列化成 JSON 记录下来

    def reset(self, scene: "SceneInfo", robot_id: int) -> None:
        """每个回合开始时调用一次。"""

    @abstractmethod
    def act(self, obs: Observation) -> Action:
        """必须是确定性的：同样的输入给出同样的输出。不允许读取 obs 以外的环境信息。"""

    def message(self) -> dict:
        """多车协商用：本步结束后向邻居广播的消息，下一步出现在邻居的 obs.neighbors[*].message 里。"""
        return {}

    def debug(self) -> dict:
        """可选：本步的调试量，会写进轨迹文件。例如 DWA 选中的代价、是否进入卡死状态。"""
        return {}
```

怎么加一个新方法：

1. 在 `src/nav/controllers/` 下写一个类，继承 `Controller`，设置 `name`，实现 `act()`；
2. 在 `src/nav/controllers/registry.py` 的 `REGISTRY` 里加一行；
3. 默认参数放 `configs/methods/<name>_default.yaml`（一个扁平的参数字典）；
4. `python scripts/run_demo.py --scene scenes/sample/random_demo.yaml --method <name>` 看效果。

**公平性约束**（写报告时这是方法之间可比的前提）：

- 控制器只能通过 `obs` 获取信息，不允许直接访问 IR-SIM 的 env。
- `reset(scene, robot_id)` 里只能用 `scene.robots[robot_id]`（自己的起点和目标）和静态信息；
  不允许看其他车的目标点，除非对方通过 `message()` 广播出来。
- 多车时每辆车是一个**独立的控制器实例**，实例之间不能共享内存（不要用类变量、全局变量传信息）。
  底座传递消息时会做深拷贝。
- `act()` 必须是确定性的。要用随机数就在 `reset()` 里用固定种子建 `np.random.default_rng`。
- 输出的动作应当自己保证在约束范围内。超限的动作会被底座裁剪并计入 `n_clipped`。
- `self.params` 里要有这个方法的**全部**参数（包括取默认值的），否则 CSV 里记录不全。

---

## 4. 回合运行与终止规则

实现在 `src/nav/env_wrapper.py`（`NavEnv`）和 `src/nav/runner.py`（`run_episode`）。

每一步的顺序：

1. 为每辆还在运行的车构建观测（所有车看到的是同一时刻的快照）；
2. 用 `time.perf_counter()` 只给 `act()` 这一个调用计时；
3. 把动作裁剪到 v ∈ [0, 1]、ω ∈ [−1.5, 1.5]，并在本步记录里标记是否发生了裁剪；
4. 调用 `env.step(...)`；
5. 读取状态，做终止判定。

终止判定（每辆车每步按这个优先级判断）：

1. **碰撞**：IR-SIM 的 `collision` 标志为真，**或者**我们自己算出车体圆和任一障碍或其他车的距离 < 0。
   两种检测做双保险，`collision_source` 记录是哪一种触发的（`irsim` / `shapely` / `both`）。
   碰撞的车立即判为失败，停在原地。同时碰到障碍和车时，`collision_with` 记 `obstacle`。
2. **成功**：我们自己计算 ‖位置 − 目标‖ < 0.3（不依赖 IR-SIM 的 `arrive` 标志，只拿它做交叉检查）。
   同一步里既碰撞又进入到达圈，算碰撞。车到达后，后续动作强制为 (0, 0)，停在原地，成为其他车的障碍。
3. **超时**：步数达到 `max_time / 0.1`（默认 1200 步）。`max_time` 在实验配置里可改。

其他规则：

- 单车：上面任何一种情况发生就结束回合。多车：每辆车单独判定，所有车都结束后回合才结束。
- 车一旦结束，结果就定了：已经到达的车后来被别的车撞上，仍然算成功（撞它的那辆算碰撞）。
- **感知半径** `sensing_radius` 由实验配置给出，`None` 表示不限。邻居按圆心距离筛选（≤ 半径算看得到），
  已经结束的车仍然会出现在邻居列表里（它还占着位置）。
- **消息有一步延迟**：t 时刻看到的是邻居在 t−1 时刻广播的消息；第 0 步和已结束的车，消息是 `{}`。
- **邻居状态** `NeighborInfo.status`：`running`（还在跑）、`arrived`（已到达，停在原地）、`collided`（已撞停）。
  它和位姿、速度一样是当前时刻的量，没有延迟：邻居在上一步结束时到达，这一步就能看到 `arrived`。
  协商时用它区分"对方停着是在让行"还是"对方已经不会再动了"。

---

## 5. CSV 字段

文件：`results/<exp>/runs.csv`，UTF-8，**每辆车每个回合一行**。列的顺序固定不变。

| 字段 | 说明 |
|---|---|
| `exp_name` | 实验名（配置里的 `name`） |
| `run_id` | 回合的唯一标识：`e<episode_id 四位>_<方法 label>_<scene_id>`，例如 `e0003_dwa_random_demo`。同一回合里的各辆车共用一个 `run_id` |
| `episode_id` | 回合在本次实验里的序号（方法在外层按配置顺序，场景在内层按 `scene_id` 排序），从 0 开始 |
| `method` | 方法名（`REGISTRY` 里的名字） |
| `method_params` | 这个回合实际使用的全部参数，JSON 字符串。同一方法跑多组参数时靠它区分 |
| `scene_id`、`scene_type`、`split`、`seed` | 来自场景的 meta.json |
| `n_robots`、`robot_id` | 场景里的车数；这一行是第几辆车（单车时是 1 和 0） |
| `sensing_radius` | 感知半径；不限或单车时为空 |
| `success` | 0 或 1 |
| `end_reason` | `success`、`collision`、`timeout` 或 `error` |
| `collision_with` | `obstacle`、`robot` 或空。边界墙算 `obstacle` |
| `collision_source` | `irsim`、`shapely`、`both` 或空 |
| `steps` | 这辆车实际执行的步数 |
| `sim_time` | 这辆车结束时的仿真时间（秒）= `steps × 0.1` |
| `path_length` | 位置序列逐段长度之和（米） |
| `completion_time` | 只有成功时才填，等于 `sim_time` |
| `astar_length` | 来自 meta.json；没有时为空 |
| `min_clearance` | 全程到**静态障碍**（含边界墙）的最小距离减去车半径。撞上障碍时 ≤ 0。不考虑其他车 |
| `min_robot_clearance` | 全程到**其他车**的最小间距（圆心距减去两个半径，即车体表面到表面）。车撞车时 ≤ 0。统计的是这辆车结束之前的时段，对象包括已经结束、停在原地的车，与感知半径无关。单车时为空 |
| `decision_ms_mean`、`decision_ms_p95`、`decision_ms_max` | 每步 `act()` 耗时的均值、95 分位、最大值（毫秒） |
| `n_clipped` | 动作被裁剪的步数 |
| `traj_file` | 轨迹文件相对 `runs.csv` 所在目录的路径，例如 `traj/e0003_dwa_random_demo_0.npz` |
| `irsim_version`、`python_version`、`cpu`、`git_commit`、`timestamp` | 运行环境信息。`git_commit` 带 `-dirty` 表示当时有未提交的改动 |

说明：

- 空单元格表示"没有值"，`pd.read_csv` 读出来是 NaN。
- `end_reason=error` 表示这个回合报错了（控制器抛异常、场景文件有问题等）。这种行的指标列没有意义，
  错误信息在 `results/<exp>/errors.log`。**一个回合出错不会中断整批实验。**
- `decision_ms_*` 受机器负载影响。`workers` 开得多时会偏大；要报告耗时，请用 `--workers 1` 单独跑。
- 同目录的 `env.json` 存了实验配置、解析后的方法参数和场景列表、硬件和软件信息。

读取示例：

```python
import json, pandas as pd, numpy as np
df = pd.read_csv("results/sample/runs.csv", encoding="utf-8")
params = json.loads(df.loc[0, "method_params"])
traj = np.load("results/sample/" + df.loc[0, "traj_file"])
```

---

## 6. 轨迹文件

`results/<exp>/traj/<run_id>_<robot_id>.npz`，里面是 10 个等长的一维数组：

| 数组 | 说明 |
|---|---|
| `t` | 这一步开始时的仿真时间（秒） |
| `x`、`y`、`theta` | 这一步开始时的位姿 |
| `v_cmd`、`w_cmd` | 这一步下发的命令（**裁剪之后**的值） |
| `v`、`w` | 这一步实际执行的速度（从 IR-SIM 读回来的） |
| `decision_ms` | 这一步 `act()` 的耗时（毫秒） |
| `clipped` | 这一步的动作是否被裁剪过（0 / 1） |

- 长度是 `steps + 1`：前 `steps` 行每步一行，**最后一行是终止时刻的位姿**，它的
  `v_cmd`、`w_cmd`、`v`、`w`、`decision_ms` 是 NaN，`clipped` 是 0。画轨迹直接用 `x`、`y` 全部的行。
- 控制器 `debug()` 返回的内容另存为同名的 `<run_id>_<robot_id>.debug.jsonl`（每步一行 JSON，
  带 `step` 和 `t`；`debug()` 返回空 dict 的步不写）。

```python
traj = np.load("results/sample/traj/e0003_dwa_random_demo_0.npz")
plt.plot(traj["x"], traj["y"])
```

---

## 7. 实验配置

`configs/experiments/*.yaml`：

```yaml
name: smoke
scenes: ["scenes/sample/*.yaml"]     # glob 模式或具体路径，相对仓库根目录；只取 split 符合要求的场景
split: sample                        # tune | test | sample；跑主实验时必须是 test
methods:
  - {name: goal_seeker, params_file: null}
  - {name: dwa, params_file: configs/methods/dwa_default.yaml}
sensing_radius: null
max_time: 120
workers: 4
save_traj: true
```

方法条目的完整写法是 `{name, params_file, params, label}`：

- `params_file` 为 `null` 时，用 `configs/methods/<name>_default.yaml`（没有这个文件就是空参数）；
- `params`（可选）：覆盖在参数文件之上的键值，参数实验用；
- `label`（可选）：同一个方法跑多组参数时用来区分各组，出现在 `run_id` 和轨迹文件名里，必须互不相同。
  例子见 `configs/experiments/param.yaml`。

运行：

```powershell
python scripts/run_batch.py --config configs/experiments/smoke.yaml
```

- 结果写到 `results/<name>/`。目录里已经有结果时会报错；加 `--overwrite` 会把旧结果**挪到**
  `results/_archive/<name>_<时间戳>/` 再重跑——实验结果不删除。
- 遍历顺序固定，仿真和控制器都是确定性的，所以同一份配置重复运行，除了耗时和时间戳，结果逐行相同。

---

## 附录 A：IR-SIM 行为的本地验证

环境：Windows 11，Python 3.12.9，ir-sim 2.12.1，shapely 2.2.0。脚本：`python scripts/verify_irsim.py`。

| # | 问题 | 结论 |
|---|---|---|
| 1 | `irsim.make(<绝对路径>, headless=True)` 会不会弹窗口，能不能步进 | **不弹窗口**（没有创建任何 figure），步进正常：以 v = 1 走 10 步，x 从 2.0 到 3.0。 |
| 2 | 两车迎面相撞时 `collision` 标志会不会变真 | **会**，两辆车的 `collision` 都变真，并且（`collision_mode: stop`）都停住。检测发生在已经重叠的那一步（两车圆心相距 0.2 m，而相切是 0.4 m）。底座仍然同时用 shapely 做双保险。 |
| 3 | `arrive` 的判定是否只看位置，`goal_threshold: 0.3` 是否生效 | **只看位置**（`arrive_mode` 默认 `position`，目标朝向与车头差 2 rad 也算到达）；阈值生效，判定是"距离 < 0.3"。注意：**到达后 IR-SIM 不会让车停下**，继续给速度它就继续走，所以底座在到达后强制动作为 (0, 0)。 |
| 4 | IR-SIM 会不会自己裁剪动作；`acce` 默认值会不会限制加速度 | **会裁剪**到 `[vel_min, vel_max]`：命令 (2, 3) 实际执行 (1, 1.5)，命令 (−1, −3) 实际执行 (0, −1.5)。`acce` 默认是 `[inf, inf]`，**不限制加速度**：从静止可以一步到 (1, 1.5)。运动学没有噪声，两次相同的仿真逐位相同。底座仍然自己先裁剪一遍（为了统计 `n_clipped`），并在加载场景时检查没有人设置 `acce`。 |
| 5 | 障碍的 `.geometry` 是不是世界坐标系；linestring 边界墙能不能参与碰撞检测 | **是世界坐标系**下的 shapely 几何体（圆是 64 边形的 Polygon，矩形和多边形是 Polygon，折线是 LineString）。边界墙能正常检测：车往右开，车体边缘碰到 x = 20 的那一步 `collision` 变真。 |
| 6 | 多车时 `env.step` 的动作怎么传 | 三种写法结果相同：`env.step([a0, a1, ...], action_id=0)`、`env.step([a0, a1, ...])`、`env.step({"robot_0": a0, ...})`。机器人的 id 是 0..N−1（先于障碍创建），名字默认是 `robot_<i>`。底座用第一种。 |
| 7 | 20 个障碍时 `env.step` 一步多少毫秒 | 单车、headless、不含控制器：均值 **1.4 ms**，p95 1.8 ms，最大 2.4 ms；`irsim.make` 约 56 ms。 |

验证过程中另外发现的三个坑（底座已经处理，写场景相关代码时要知道）：

8. **世界 YAML 不能有非 ASCII 字符。** IR-SIM 用系统默认编码打开 YAML，中文 Windows 上是 GBK，
   文件里有 UTF-8 的中文注释就会 `UnicodeDecodeError`。`write_scene` 只写 ASCII，`load_scene` 遇到非 ASCII 直接报错。
9. **多边形和折线障碍必须显式写 `state: [0, 0, 0]`。** 顶点是相对 `state` 的局部坐标，而不写 `state`
   时 IR-SIM 的默认值不是原点（实测顶点被平移了 (1, 1)）。`make_world_yaml` 会自动写上。
10. **IR-SIM 的碰撞检测是"相交即碰撞"**（含刚好相切），而且圆是 64 边形近似。底座自己的判定是
    "精确圆的距离 < 0"。两者只在刚好擦边时可能不同，这时 `collision_source` 会是 `irsim` 或 `shapely` 而不是 `both`。

---

## 附录 B：DWA v0 的已知问题

DWA v0（`src/nav/controllers/dwa.py`，参数 `configs/methods/dwa_default.yaml`，**未调参**）的行为：

- 三项代价各自归一化到 [0, 1] 后加权求和：朝向（预测终点处朝向与"终点→目标"方向的夹角 / π）、
  净空（1 − min(净空, clearance_cap) / clearance_cap）、速度（(1 − v) / 1）；
- 预测轨迹上任一点"距离 − 半径 − 安全余量 ≤ 0"就丢弃；全部被丢弃时输出 (0, 0)，`debug()` 里 `stuck=True`；
- 邻居车当成当前位置的静止圆；
- **没有任何脱困策略**（上游 PythonRobotics 的 `robot_stuck_flag_cons` 强制转向被去掉了）。

**已知问题：正对障碍时会减速到 0 并一直停着。** 用默认权重（1.0 / 0.5 / 0.5），三个单车样例场景都是
120 s 超时：车在离障碍约 1 m（`clearance_cap`）处停住。这不是碰撞，`stuck` 也没有触发——
是"停着不动"成了代价最小的选择：正对障碍时减速让净空代价下降得比速度代价上升得快；停下之后，
原地转向只会让朝向代价变差。

2026-11-20 试过的几组权重（朝向 / 净空 / 速度），没有一组能同时通过 random_demo 和 narrow_demo：

| 权重 | random_demo | narrow_demo | u_shape_demo |
|---|---|---|---|
| 1.0 / 0.5 / 0.5（默认） | 超时，停在第一个圆前 | 超时，停在墙前 | 超时，停在 U 内部、底边前 |
| 1.0 / 0.2 / 1.0 | 超时，停在 (15.5, 14.4) | 成功，191 步 | 超时 |
| 1.0 / 0.1 / 0.5 | 超时 | 超时 | 超时 |
| 0.3 / 0.2 / 1.0 | 成功，283 步，25.4 m | 超时，沿墙开到角落 | 超时 |
| 0.5 / 0.2 / 1.0 | 超时 | 成功，182 步 | 超时 |
| 0.3 / 0.5 / 1.0 | 超时 | 超时 | 超时 |
| 1.0 / 0.2 / 0.5，cap = 0.5 | 超时 | 超时 | 超时 |

处理方式（已与东格确认）：默认参数保持原样；`tests/test_dwa_smoke.py` 里"random_demo 上到达目标"
那一条标为 `xfail`；问题留给调参（只用 tune 集，产出 `dwa_tuned.yaml`）和脱困改进项。
U 形场景超时是基础 DWA 的预期行为。

不受这个问题影响、有测试保证的性质：单车静态场景里 DWA 不会碰撞（最小净空始终 ≥ 安全余量）；
前向预测与 IR-SIM 的运动学逐步一致；空旷场地能到达目标；输出确定、不超限。
