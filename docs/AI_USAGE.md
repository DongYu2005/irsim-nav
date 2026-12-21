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

---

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

**我做了哪些检查和修改**：提出调参方案。我确认接受单稳定区域细调，审阅了实验摘要、并列候选限制和安全裕量结果，并要求补充脚本哈希变化说明、修正文案及复核最低净空场景；调参脚本、实验运行、数据核对和结果修正均由 AI 完成，我没有修改调参算法或实验数据。

---

## 2026-12-08　DWA 零锁诊断与五折调参（津宁，QoderCN）

**让 AI 做了什么**：先结合 DWA 代码、逐步 debug 和轨迹确认停车原因，再新增 `scripts/tune_dwa.py` 与 `tests/test_tune_dwa.py`，实现 144 组非均匀粗网格、五折轮转、代价型零锁与无可行轨迹停车分类、稳定区域细调、Pareto 候选筛选和配对确认；仅使用 sample 做单次原因诊断及 `split=tune` 做调参，未读取或运行 `split=test`，未修改 DWA 核心、默认参数或公共接口。

**停车原因诊断**：默认 DWA 在 `random_demo` 第 80 步、8.0 s 后持续输出 `(0,0)`，最后 10 s 位移为 0，但 `stuck=True` 次数为 0，停车时 28/28 候选有效。停止、最优前进和最优原地转向的总代价分别为 0.529541、0.530725、0.534121：前进的净空惩罚略高于速度收益，原地转向又增加朝向惩罚，因此 `(0,0)` 成为局部最优。当前基础 DWA 去掉了上游防卡死转向，停车后无法自行恢复。

**实际执行的实验**：默认参数基线为 15 个 tune 场景，全部超时且均为持续代价型零锁，无碰撞、error 或动作裁剪。粗筛为 144 组 × 15 场景，共 2160 回合，407 次成功、1685 次代价型零锁、68 次运动中超时；所有组均无碰撞、error 或动作裁剪。默认参数结果与 baseline 逐场景一致。脚本与核心专项测试为 16 passed / 1 xfailed，完整测试为 109 passed / 2 skipped / 1 xfailed。

**单稳定区域决策**：粗筛识别出一个稳定区域，中心为 `clearance_gain=0.25`、`velocity_gain=3.0`、`predict_time=3.0`、`clearance_cap=1.0`，包含 15 个节点、12 个稳定中心、支持度 67。用户确认接受单区域细调，AI 仅放宽“至少两个区域才能继续”的执行限制，未改变稳定性阈值或细网格。细调新增 80 组、1200 回合，650 次成功；合并粗筛后共 224 组、3360 回合。

**正式参数**：用户选择预设规则排名第一的候选，完整配置见 `configs/methods/dwa_tuned.yaml`，搜索参数为 `clearance_gain=0.3125`、`velocity_gain=3.0`、`predict_time=3.5`、`clearance_cap=0.75`。单进程确认 30 回合中，默认参数为 0/15 成功，A 为 13/15，其中 random 5/5、narrow 3/5、U 形 5/5；A 的剩余两次零锁为 `narrow_tune_1000` 和 `narrow_tune_1004`，无运动中超时。确认结果与粗筛/细调缓存逐场景一致，最低净空为 0.05 m，仍无碰撞、error 或动作裁剪。

**特殊情况（非正式结果）**：另发现 `clearance_gain=0.25`、`velocity_gain=3.75`、`predict_time=3.5`、`clearance_cap=1.25` 在 15 个 tune 场景中完全消除持续代价型零锁，但成功仅为 10/15，其中 random 3/5、narrow 2/5、U 形 5/5，仍有 5 个运动中超时；无碰撞、error 或动作裁剪，最低净空约 0.0501 m。该结果仅记录于 `results/tune_dwa_fine/special_cases.json`，没有为选择它修改预设规则，也不作为正式配置、独立泛化证据或“运动中超时优于停滞”的结论。

**限制与人工检查**：五折粗筛、细调和最终选择反复使用同一组 15 个 tune 场景，结果不作为独立泛化性能。用户要求先诊断再调参、确定 144 组网格、接受单稳定区域、在三个 Pareto 候选中选择最高成功率的版本，并求如实补充无零锁的特殊情况；AI 独立复核算术指标、零锁类型、稳定区域、候选排名和确认实验一致性。

---

## 2026-12-15　主实验、参数实验、演示视频粗剪（浩文，Claude Code）

**让 AI 做了什么**：

- 跑主实验 `results/main/`（`--workers 1`，决策耗时可直接报告）和参数实验 `results/param/`（APF `d0` = 0.75 / 1.25 / 1.75 m）；另加补充实验 `configs/experiments/param_dwa.yaml` → `results/param_dwa/`（DWA `clearance_gain` ×0.5 / ×1 / ×2）。三组都在配置提交之后重跑，`git_commit` 不带 `-dirty`；
- 用 `scripts/make_clip.py` 导出演示视频片段，并用 ffmpeg 加英文标题卡拼成约 2.5 分钟的粗剪（视频不进仓库）。

**我做了哪些检查和修改**：

（浩文填写）

---

## 2026-12-12　APF 确定性逃逸、GNRON 门控与窄通道消融（津宁，QoderCN）

**让 AI 做了什么**：新增独立的 `APFEscapeController`，以三个开关实现停滞检测、确定性左右探测与虚拟目标逃逸、GNRON 目标距离门控、窄通道自适应和滞后恢复；新增默认配置、G0–G4 实验配置、单元测试和结果汇总脚本。基础 `APFController`、公共接口、DWA、场景和现有分析模块均未修改。

**人工确认点与分支基线**：开始时 PR #26 仍未合并，AI 按原约束停止。随后用户明确要求暂时忽略合并状态，允许评估从当下 main 或 `feat/apf-tune` 新建分支并继续。AI 选择从 `feat/apf-tune@6bfd755` 创建普通分支 `feat/apf-escape`，未使用 worktree，未合并或 rebase。AI 当时把用户的继续执行指令误作了对 A6 定量方案的逐项确认；用户随后指出其本意是先讨论方案，因此该确认表述无效。初始数值仅作为 AI 提出的实现初值，后续 B 特别判例、C 推荐门洞方案、A/C 优先级复评和最终消融分别由用户明确确认。该分支在 PR #26 合并前仍依赖调参分支，不直接推送 main。

**实际执行与验证**：使用项目 `.venv/Scripts/python.exe`，先运行 `python -m pytest tests/test_apf.py tests/test_apf_escape.py -q` 和完整 `python -m pytest -q`。随后分别用 `scripts/run_batch.py --config configs/experiments/apf_escape_g0.yaml` 至 `apf_escape_g4.yaml` 跑 15 个 tune 场景，共 75 回合；首轮 G2/G4 仅为 6/15 成功，旧结果通过 `--overwrite` 自动归档到 `results/_archive/` 后重跑这两组，共增加 30 回合。最终用 `scripts/summarize_apf_escape.py` 生成对照表和案例记录。完整测试最终为 123 passed / 2 skipped / 1 xfailed，已知 DWA xfail 未处理。

**问题复现与修改**：首轮 U 形轨迹显示左右各 100 步后周期性返回同一局部极小值。AI 先加入 `u_shape_tune_1000` 回归测试并确认 timeout，再将逃逸切向改为随最近障碍法向更新，同时保持左右侧锁定；该测试随后变为 success。窄通道测试初次失败是测试墙体方向写反，只修正测试几何，没有改控制器迎合错误测试。G0 全量核对初次出现的不一致来自终止动作中的 NaN 比较口径，改用 NaN 等值比较后，15 个场景的位置、航向和动作轨迹均与相同参数的基础 APF 完全一致。

**最终结果与限制**：G0–G4 成功数依次为 3、3、9、3、9（每组 15 回合），所有正式回合均无碰撞、无 error、`n_clipped=0`。G2/G4 在 random 为 5/5、U 形为 3/5、narrow 为 1/5；`u_shape_tune_1000/1001/1004` 均从 G0 超时变为成功，轨迹和 debug 留在本地不入库。成功回合平均绕远比由 G0 的 0.0573 增至 G2 的 0.4199，逃逸带来明显探索代价。GNRON 与窄通道组没有新增成功，G4 相对 G2 没有总体成功率提升；两个 U 形场景和四个窄通道场景仍超时。当前 GNRON 是斥力门控近似而非完整势场梯度，窄通道宽度估计在多数门前受阻位置不可靠，不能据此声称模块 B/C 已验证有效。所有设计和实验只读取、运行 split=tune，未读取或运行 split=test。

**我做了哪些检查和修改**：用户指出方案确认流程被跳过，AI 随后停在本地草案并重新讨论 B/C；用户明确否决立即远程推送，后续才分别批准 B/C 实现和正式消融。AI 复核了开关退化、状态切换、动作限幅、实验参数一致性、失败结果归档和成功案例 debug。是否使用 `Closes #8` 尚未获得用户或组长确认，后续 PR 默认只用 `Refs #8`。

---

## 2026-12-21　GNRON 特别判例、门洞穿越与最终消融（津宁，QoderCN）

**人工确认的实施边界**：用户明确选择 B 只增加一个不扩展 tune 集的特别判例，C 采用 AI 推荐的共线墙区间门洞方案；A/C 优先级先按“先获得者持有目标、失败释放”执行，效果不佳时重新讨论。用户随后单独批准分析并修复 `narrow_tune_1004` 的重复捕获，最后明确批准正式消融和本地提交。未推送、未创建 PR。

**B 特别判例**：在 pytest 临时目录用 `make_scene` 构造 `start=(2,2,0)`、`goal=(8,2)` 和目标后方圆形障碍 `center=(8.9,2), radius=0.4`。实际 IR-SIM 回合中，基础 APF 在 0.3 m 到达圈外超时，仅开启 GNRON 后成功，最小净空为正、`n_clipped=0`，且 debug 确实出现 `gate<1 且 F_rep>0`。该场景不写入 `scenes/`，不计入 G0–G4，证明的是 B 的机制有效性而非 tune 集独立收益。

**C 实现与探索**：新增私有几何模块 `apf_opening.py`，用目标视线求交、共线墙区间和门柱深度估计生成确定性的前后引导点，不读取场景 id/type/meta 或门洞坐标。主控制器新增 APPROACH/CROSS/BLOCKED、单一 `target_source`、墙体系宽度估计和同一门洞二次失败锁定。开发中先发现入口原斥力阻碍穿越，再加入 `narrow_side_gain=0.20`，净空不超过 0.15 m 时恢复完整斥力；随后发现 1004 的固定 0.8 m 引导点位于 3.7 m 深门柱内部，修正为超出完整门柱深度，并检查接近路径。上述数值均为 tune 开发初值，不作为普遍最优参数。

**最终正式消融**：在提交 `ceec898` 固定实现后，对 G0–G4 分别运行 `scripts/run_batch.py --config configs/experiments/apf_escape_g<组号>.yaml --overwrite`，相同 15 个 tune 场景共 75 回合，旧五组结果全部自动归档。G0–G4 成功数依次为 3、3、9、6、12；random 成功数依次为 2、2、5、2、5，U 形为 0、0、3、0、3，narrow 为 1、1、1、4、4。五组均为 0 碰撞、0 error、0 动作裁剪。G3 独立新增 `narrow_tune_1000/1001/1003` 成功，G4 相对 G2 也新增这三个场景，支持 A 与 C 各自有效；G1 仍无 tune 独立收益，B 的证据来自上述特别判例。

**结果限制**：`narrow_tune_1004` 二次失败后已锁定门洞，不再无限捕获，A+C 中 A 能接管，但仍超时；`u_shape_tune_1002/1003` 也仍超时。G3/G4 最低净空为 0.1677 m，虽无碰撞但安全余量较小。成功回合绕远比 G2 为 0.4199、G4 为 0.3230，均高于 G0 的 0.0573，且成功集合不同，不作同轨迹因果解释。所有正式实验只用 split=tune，没有读取或运行 split=test。

**测试与哈希说明**：最终完整测试为 131 passed / 2 skipped / 1 xfailed，保留 DWA 已知 xfail。G0 的 env 哈希为 `ceec898`；顺序运行后续组时，前一组已跟踪的 runs/env 文件更新使工作区显示 dirty，因此 G1–G4 记录为 `ceec898-dirty`。受测控制器、配置和测试在该次批量运行期间未再修改，汇总脚本和文档是在结果完成后才更新；没有改写 env 哈希。汇总脚本补充门洞检测、穿越和锁定计数，案例表同时保留 G0/G2/G3/G4 结果与本地 debug 链接。

---

<!-- 模板：复制下面这段往后加

## YYYY-MM-DD　做了什么（谁，用的什么工具）

**让 AI 做了什么**：

**我做了哪些检查和修改**：

-->

## 2026-12-20　分析与作图（天健，OpenAI Codex）

Codex 辅助检索并整理四篇文献笔记，编写统计、分类、轨迹、参数及复核脚本和补充测试，生成 docs/analysis 下的表格、图和案例说明。没有复制外部算法代码。

自动复核包括对照 Issue #14–17 与仓库接口，核对三组回放和原始 CSV，检查样例与阈值测试、图例、参数分组和停车诊断。修正净空统计样本范围，避免缺失轨迹时误判非停滞超时，并按原实验 NumPy 版本复查 APF 路径差异。以上是工具执行记录，个人阅读与人工复核情况待本人补记。
