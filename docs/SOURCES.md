# 复用代码与依赖的来源

复用了别人的代码或者明显参考了别人的实现，都要在这里记一条：出处、版本或提交号、许可证、改了哪些地方。

## 1. IR-SIM（仿真平台，作为依赖使用，未修改）

| 项目 | 内容 |
|---|---|
| 仓库 | https://github.com/hanruihua/ir-sim |
| 版本 | v2.12.1，从 PyPI 安装（`ir-sim==2.12.1`） |
| 上游提交 | 标签 `v2.12.1` 指向 `c75f20d`（c75f20dad5532e067acca25bc0f8112c9290e222，2026-11-11，"version bump to 2.12.1"）。任务书里记的是 `dbfb4f9`（dbfb4f980c8f1c94171bffae3f67c58ad84dbdf1，2026-11-12，"docs: pin build dependency for v2.12.1 recovery"），它是标签之后一天的一个文档提交。两个都记在这里，以标签为准。（2026-11-20 用 `git ls-remote --tags` 和 GitHub API 查到。） |
| 许可证 | MIT |
| 用法 | 通过 `irsim.make()` 创建环境，`env.step()` 步进，读取 `robot.state / velocity / collision / arrive` 和 `obstacle.geometry`。没有复制或修改它的源码。 |

使用中确认过的行为记录在 `docs/interface.md` 附录 A。

## 2. PythonRobotics 的 DWA（参考并改写）

| 项目 | 内容 |
|---|---|
| 仓库 | https://github.com/AtsushiSakai/PythonRobotics |
| 文件 | `PathPlanning/DynamicWindowApproach/dynamic_window_approach.py` |
| 作者 | Atsushi Sakai (@Atsushi_twi)、Göktuğ Karakaşlı |
| 上游提交 | `ef64608`（ef64608ceb0012f2a0b3d532fddc80243e807cfa），2026-11-20 读取时 master 分支的 HEAD |
| 许可证 | MIT（仓库根目录的 LICENSE 文件） |
| 本仓库对应文件 | `src/nav/controllers/dwa.py` |

沿用的部分：整体流程（由速度约束和加速度约束求动态窗口 → 在窗口内按分辨率采样 (v, ω) → 恒速前向预测 →
朝向、速度、障碍三项代价加权 → 取代价最小的一组）以及 `calc_dynamic_window`、`calc_to_goal_cost` 的算法。

改动的部分：

1. 速度范围改为 v ∈ [0, 1]、ω ∈ [−1.5, 1.5]（上游的最低线速度是 −0.5 m/s，可以倒车）；车半径 0.2 m。
2. 障碍距离改用 `ObstacleMap.distance`（圆、多边形、折线），上游是点障碍。
3. 运动模型改成与 IR-SIM 的差速模型一致（先按旧朝向走一步，再更新朝向；上游是先转后走）。
4. 三项代价各自归一化到 [0, 1]；障碍代价由上游的 `1 / min_r` 改为带饱和的线性形式；
   预测轨迹上任一点"距离 − 半径 − 安全余量 ≤ 0"就丢弃。
5. 增加了把邻居车当成静止圆的处理。
6. **去掉了**上游的 `robot_stuck_flag_cons` 防卡死强制转向；所有候选都无效时返回 (0, 0)。
7. 上游的双重 for 循环改成了 numpy 向量化，代码是重写的，没有直接复制上游的函数体。
8. 去掉了上游的矩形车体、画图和主循环。

## 3. 其他依赖（未修改，从 PyPI 安装，版本见 requirements.txt）

| 包 | 用途 | 许可证 |
|---|---|---|
| numpy | 数值计算 | BSD-3-Clause |
| shapely | 几何距离计算 | BSD-3-Clause |
| matplotlib | 预览图、作图 | PSF 风格（matplotlib license） |
| PyYAML | 读写 YAML | MIT |
| pandas | 读写 CSV、统计 | BSD-3-Clause |
| pytest | 测试 | MIT |
