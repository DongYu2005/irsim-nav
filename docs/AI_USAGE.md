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

## 2026-12-08　APF 五折调参（津宁，QoderCN）

**让 AI 做了什么**：按我提出的五折轮转、粗筛加稳定区域细调方案，新增 `scripts/tune_apf.py` 和 `tests/test_tune_apf.py`，实现 15 个 tune 场景的五折轮转、81 组粗网格、稳定区域识别、局部细调、候选选择和配对确认；仅使用 `split=tune`，未修改 APF 公式、默认参数、公共接口或 `analysis/`。

**实际执行的实验**：以下实验过程由 AI 按上述方案独立执行：smoke 为 2 组 × 3 场景，共 6 回合；粗筛为 81 组 × 15 场景，共 1215 回合；细调新增 80 组，共 1200 回合；最终默认参数与调参参数各确认 15 回合，共 30 回合。所有正式实验均为 0 碰撞、0 error、0 动作裁剪，完整测试为 108 passed / 2 skipped / 1 xfailed。

**单稳定区域决策**：粗筛只识别出一个稳定区域，中心为 `d0=1.0`、`ratio=0.25`、`k_w=2.0`、`k_v=1.5`，包含 9 个节点、支持度 41。用户确认接受单区域细调，没有降低稳定中心或邻域支持阈值。粗筛后脚本仅放宽了“至少两个区域才能继续”的执行限制，排名、五折隔离和稳定区域定义未变；当前算法重新计算得到相同区域。收尾时只修正了单/多区域表述。

**最终参数与限制**：选出 `d0=1.25`、`ratio=0.1875`、`k_w=2.5`、`k_v=1.5`，完整配置见 `configs/methods/apf_tuned.yaml`。tune 成功数由默认的 1/15 提高到 3/15，其中 random 为 2/5、narrow 为 1/5、U 形仍为 0/5。多组候选并列，第一名与第二名的总时间指标仅差一个控制周期，因此该结果只是确定性的代表候选，不是唯一或显著最优解。五折选择反复使用同一组 15 个场景，不作为独立泛化性能。

**安全复核**：确认实验中默认参数的最小净空为 0.4606 m，调参参数为 0.3001 m，均出现在 `narrow_tune_1002`。逐轨迹检查显示调参参数在 26.7 s 成功、最低净空仍为正，默认参数最终停滞；无碰撞或动作超限。共同成功的 `random_tune_1003` 上，调参参数完成时间为 26.4 s，默认为 27.5 s。

**我做了哪些检查和修改**：调参方案由我提出。我确认接受单稳定区域细调，审阅了实验摘要、并列候选限制和安全裕量结果，并要求补充脚本哈希变化说明、修正文案及复核最低净空场景；调参脚本、实验运行、数据核对和结果修正均由 AI 完成，我没有修改调参算法或实验数据。

---

<!-- 模板：复制下面这段往后加

## YYYY-MM-DD　做了什么（谁，用的什么工具）

**让 AI 做了什么**：

**我做了哪些检查和修改**：

-->
