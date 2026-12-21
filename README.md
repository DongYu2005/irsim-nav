# irsim-nav

课程期末大作业 A 题：移动机器人避障导航，仿真平台 [IR-SIM](https://github.com/hanruihua/ir-sim)。

- 基础任务：在随机障碍、U 形、狭窄通道三类场景上比较人工势场法（APF）和动态窗口法（DWA）。
- 扩展：多车去中心化避障（每辆车只能感知半径 r 内的其他车，通过消息协商让行）。

场地 20 m × 20 m；圆形差速小车，半径 0.2 m；控制周期 0.1 s；0 ≤ v ≤ 1 m/s，|ω| ≤ 1.5 rad/s；
到目标中心 0.3 m 以内且全程无碰撞算成功；碰撞或 120 s 超时终止。

**写代码前先读 [docs/interface.md](docs/interface.md)（接口约定）和 [CONTRIBUTING.md](CONTRIBUTING.md)（协作约定）。**

## 安装

需要 Python 3.10 以上（CI 用 3.11，底座在 3.12 上开发）。在 PowerShell 里：

```powershell
git clone https://github.com/DongYu2005/irsim-nav.git
cd irsim-nav
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
pip install -e .
pytest -q
```

用 conda 也可以：`conda create -n irsim-nav python=3.11`，激活后同样执行最后三行。

`pytest -q` 应当全部通过；还没实现的模块（APF、场景生成器、分析脚本）显示为 skipped，
DWA 有一条已知问题显示为 xfailed（见 docs/interface.md 附录 B）。

## 快速上手

```powershell
# 开窗口看一个场景
python scripts/run_demo.py --scene scenes/sample/u_shape_demo.yaml --method dwa
python scripts/run_demo.py --scene scenes/sample/narrow_demo.yaml --method goal_seeker
python scripts/run_demo.py --scene scenes/sample/multi_circle4.yaml --method dwa --sensing-radius 5

# 保存动画（gif，路径在结束时打印）
python scripts/run_demo.py --scene scenes/sample/random_demo.yaml --method dwa --save-ani

# 批量实验，不开窗口；结果在 results/smoke/
python scripts/run_batch.py --config configs/experiments/smoke.yaml
```

`run_batch.py` 的结果目录里已经有数据时会报错；加 `--overwrite` 会把旧结果挪到 `results/_archive/` 再重跑。

## 目录

```
configs/
  world_template.yaml      IR-SIM 世界模板（题目约束写在这里）
  methods/                 各方法的参数：<方法名>_default.yaml、<方法名>_tuned.yaml
  experiments/             批量实验配置：smoke / main / param / tune_dwa_multi / 多车 multi*_r2、r4、r8
scenes/
  sample/                  5 个手写样例场景（3 个单车 + 2 个多车）
  tune/  test/             调参集、测试集（浩文生成）
  multi/  multi2/          多车评测场景，第一轮 13 个、第二轮 10 个（东格）
  multi3/  multi3_dev/     多车随机变体，评测集 84 个、开发集 21 个（第三轮，scripts/make_multi_variants.py）
src/nav/
  types.py                 数据结构和题目常量：Pose、Action、Observation、SceneInfo、EpisodeRow
  geometry.py              ObstacleMap：到障碍的距离查询
  scene_io.py              读写"场景 YAML + meta.json"，生成预览图
  env_wrapper.py           NavEnv：封装 IR-SIM，观测、步进、终止判定、计时、记录轨迹
  runner.py                run_episode、run_batch（多进程），写 CSV / 轨迹 / env.json
  controllers/
    base.py                Controller 抽象基类
    registry.py            方法名 → 类
    goal_seeker.py         只朝目标走、不避障的基线（测试底座用）
    dwa.py                 DWA 核心（东格）
    apf.py                 【桩】APF（津宁）
  scenes/                  【桩】generator.py、feasibility.py（浩文）
  multi/                   多车扩展（东格）：planner.py、controllers.py、report.py、stats.py，见 docs/multi.md
analysis/                  【桩】summary / plot_traj / plot_param / classify_fail（天健）
scripts/                   run_demo.py、run_batch.py、make_sample_scenes.py、verify_irsim.py
results/sample/            样例数据（给分析脚本用），已提交
tests/                     pytest；他人模块的验收测试在实现前自动 skip
docs/                      interface.md、SOURCES.md、AI_USAGE.md、literature/
```

## 分工

| 谁 | 模块 | 从哪里开始 |
|---|---|---|
| 东格 | 底座、DWA 核心、多车扩展 | — |
| 津宁 | APF、调参、避障改进 | `src/nav/controllers/apf.py` 的文档，`tests/test_apf.py` |
| 浩文 | 场景生成、可行性检查、主实验和参数实验、演示视频 | `src/nav/scenes/` 的文档，`tests/test_generator.py` |
| 天健 | 文献调研、结果统计、作图、失败分析 | `analysis/` 的文档，`results/sample/`，`tests/test_analysis.py` |

每个桩文件的 docstring 里写了要实现什么；对应的验收测试现在是 skip，实现之后会自动变成真正运行。
任务和截止日期见 GitHub Issues。

## 参考数据

**单步耗时**（Windows 11，AMD64 Family 25 Model 117，16 逻辑核，Python 3.12.9，单进程，headless）：

| 项目 | 耗时 |
|---|---|
| `env.step`，20 个障碍 + 边界墙，单车，不含控制器 | 均值 1.4 ms，p95 1.8 ms |
| DWA `act()`，默认参数（最多 5 × 7 = 35 条候选轨迹 × 20 个预测步） | 均值约 1 ms，p95 约 2 ms |
| goal_seeker `act()` | 约 0.01 ms |

DWA 每个回合的头一两步会慢到几十毫秒（第一次调用的初始化开销），所以 `decision_ms_max` 偏大，
比较方法时看均值和 p95。耗时受机器负载影响，要报告耗时请用 `--workers 1` 单独跑。

**底座 v0 在样例场景上的结果**（`results/sample/`，DWA 是未调参的默认参数）：

| 场景 | goal_seeker | dwa（v0，未调参） |
|---|---|---|
| random_demo | 碰撞（撞上第一个圆） | 超时（停在第一个圆前） |
| u_shape_demo | 碰撞（撞上 U 的底边） | 超时（停在 U 内部） |
| narrow_demo | 成功 | 超时（停在墙前） |

DWA v0 正对障碍时会减速停住，这是去掉脱困策略后的已知问题，留给调参和改进项，详见
[docs/interface.md 附录 B](docs/interface.md)。

## 文档

- [docs/interface.md](docs/interface.md)：接口约定（场景格式、观测与动作、控制器基类、终止规则、CSV 和轨迹字段、实验配置），附 IR-SIM 行为验证结果
- [docs/multi.md](docs/multi.md)：多车扩展（全局路径 + DWA + 预约式协商，14 种方法的设计和三轮评测结果）
- [CONTRIBUTING.md](CONTRIBUTING.md)：分支、PR、调参和实验数据的约定
- [docs/SOURCES.md](docs/SOURCES.md)：复用代码的来源和许可证
- [docs/AI_USAGE.md](docs/AI_USAGE.md)：AI 辅助使用记录
