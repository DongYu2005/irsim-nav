# AI 辅助使用记录

用了 AI 辅助（写代码、写文档、查资料、调试）就在这里记一笔，按时间往下加。
每条写清楚：谁、什么时候、用的什么工具、让它做了什么、**你自己检查和修改了什么**。

---

## 2026-11-20　底座 v0（东格，Claude Code）

**工具**：Claude Code（Anthropic 的命令行编程助手）。

**输入**：一份任务书（项目背景、目录结构、接口约定、要实现的内容、要创建的 Issue 清单）。

**由 AI 生成的文件和功能**：

| 范围 | 内容 |
|---|---|
| 仓库骨架 | `pyproject.toml`、`requirements.txt`、`.gitignore`、`README.md`、`CONTRIBUTING.md`、`.github/`（PR 模板、Issue 模板、CI） |
| 底座代码 | `src/nav/types.py`、`geometry.py`、`scene_io.py`、`env_wrapper.py`、`runner.py`，`src/nav/controllers/base.py`、`registry.py`、`goal_seeker.py` |
| DWA 核心 | `src/nav/controllers/dwa.py`、`configs/methods/dwa_default.yaml`（参考 PythonRobotics 改写，见 `docs/SOURCES.md`） |
| 桩和需求说明 | `src/nav/controllers/apf.py`、`src/nav/scenes/generator.py`、`feasibility.py`、`analysis/*.py`、`configs/methods/apf_default.yaml`（只有函数签名和 docstring，没有实现） |
| 配置和场景 | `configs/world_template.yaml`、`configs/experiments/*.yaml`、`scenes/sample/` 下的 5 个样例场景（由 `scripts/make_sample_scenes.py` 生成，坐标是 AI 手写的） |
| 脚本 | `scripts/run_demo.py`、`run_batch.py`、`make_sample_scenes.py`、`verify_irsim.py` |
| 测试 | `tests/` 下全部文件 |
| 文档 | `docs/interface.md`（正文来自任务书，附录 A、B 是 AI 根据本地实测结果写的）、`docs/SOURCES.md`、本文件的这一条 |
| 样例数据 | `results/sample/`（AI 运行 `run_batch.py` 生成） |
| GitHub | 创建仓库、labels、milestones、issues |

**AI 做过的验证**：在本机（Windows 11，Python 3.12.9）跑了 `scripts/verify_irsim.py`（任务书第 9 节的 7 项）、
`pytest -q`、`run_demo.py`（带窗口和不带窗口）、`run_batch.py`。结果记录在 `docs/interface.md` 附录和 README。

**AI 自己拿主意、需要我确认的地方**：见交付时的汇报（与任务书不一致的地方）。其中 DWA 默认参数在
random_demo 上超时一事，AI 按任务书的要求先停下来问了我，我选择保持默认参数、把那条测试标为 xfail。

**我做了哪些检查和修改**：

（东格填写）

---

## 2026-11-21　场景生成器、可行性检查、调参集 / 测试集、示例动图（浩文，Claude Code）

**让 AI 做了什么**：

- 实现 `src/nav/scenes/generator.py`（三类场景的采样规则写在 `generate()` 的 docstring 里）和 `src/nav/scenes/feasibility.py`；
- 新增 `scripts/make_scenes.py`，生成 `scenes/test/`（3 类 × 10，种子 0~9）和 `scenes/tune/`（3 类 × 5，种子 1000~1004），以及每个集合的 `overview.png`；
- 用 `feasibility.check` 复核 `scenes/sample/` 三个单车样例的 `astar_length`；
- 录制 `docs/media/` 下的示例动图（Issue #9）。

**我做了哪些检查和修改**：

（浩文填写：逐张看过预览图？场景难度是否合适？）

---

## 2026-11-30　基础 APF 实现（津宁，QoderCN）

**让 AI 做了什么**：根据接口文档和默认公式实现 `APFController` 的引力、静态障碍与邻居斥力、动作映射、限幅和调试信息；补充公式级测试，并运行 APF 测试、三个单车样例和完整测试集。

**AI 做过的验证**：`tests/test_apf.py` 为 8 passed；三个样例均正常跑完且 `n_clipped=0`，结果均为 timeout；完整测试为 66 passed / 10 skipped / 1 xfailed。

**我做了哪些检查和修改**：确认新增了 `F_eps=0.05`、`rho_min=0.05` 两个数值保护参数； `debug()` 中力字段使用标量范数；代码公式与实验结果由我继续复核无误。
## 2026-11-25　演示视频素材工具（浩文，Claude Code）

**让 AI 做了什么**：

- 新增 `src/nav/video.py` 和 `scripts/make_clip.py`：从 `results/<exp>/` 的 runs.csv 和轨迹回放，导出同一场景多个方法并排、按仿真时间同步的动画（mp4 / gif），`--list` 列出各场景各方法的结果用来挑素材；
- 新增 `tests/test_video.py`（用 `results/sample` 测试）和 `docs/video.md`（Issue #13 的分镜和生成步骤）。

**我做了哪些检查和修改**：

（浩文填写）

---

<!-- 模板：复制下面这段往后加

## YYYY-MM-DD　做了什么（谁，用的什么工具）

**让 AI 做了什么**：

**我做了哪些检查和修改**：

-->
