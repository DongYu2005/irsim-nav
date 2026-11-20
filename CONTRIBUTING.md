# 协作约定

## 流程

1. **不直接推 main。** 所有改动走 Pull Request，由东格 review 后合并。
   （main 已开启分支保护：必须通过 PR 合并，并且要有 1 个 approve；直接 push 会被拒绝。）
2. 开工前先看对应的 Issue，有疑问直接在 Issue 下面问。
3. 从最新的 main 拉分支，分支命名 `feat/<模块>-<简述>`，例如：
   - `feat/apf-basic`
   - `feat/scenes-generator`
   - `feat/analysis-summary`

   修 bug 用 `fix/<模块>-<简述>`，只改文档用 `docs/<简述>`。
4. **提 PR 前本地先跑 `pytest -q`**，全部通过再提。PR 里关联对应的 Issue（写 `Closes #编号`）。
5. PR 尽量小：一个 PR 做一件事，方便 review。

```powershell
git checkout main
git pull
git checkout -b feat/apf-basic
# ……写代码……
pytest -q
git add -A
git commit -m "apf: 实现基础版势场法"
git push -u origin feat/apf-basic
gh pr create --fill
```

## 规则

- **不改别人模块的接口。** `docs/interface.md` 是合同：数据结构（`types.py`）、`Controller` 基类、
  `ObstacleMap` 的方法、CSV 列、轨迹字段、场景格式、实验配置格式。需要改就先开 Issue 跟东格商量，
  商量好之后由东格统一改，并通知所有人。只改自己模块内部的实现不受这条限制。
- **调参只能用 `split=tune` 的场景。** `split=test` 的场景只用来跑最终的主实验和参数实验，
  不能看着测试集的结果回头改参数。调好的参数存成 `configs/methods/<方法名>_tuned.yaml`，
  调参过程（试了哪些值、依据是什么）记在 PR 说明或 `docs/` 里。不要改 `*_default.yaml`。
- **任何实验结果都不能删除，包括失败的。** 失败的回合、不好看的数据都是报告的素材。
  - `results/<实验名>/` 下的 `runs.csv` 和 `env.json` 要提交；`traj/` 体积大，不进仓库，自己留好。
  - 重跑同名实验用 `--overwrite`，旧结果会自动挪到 `results/_archive/`，不会被覆盖。
  - 发现某次结果有问题（比如代码有 bug），不要删，在 PR 或 Issue 里说明原因，换一个实验名重跑。
- **AI 使用要记录。** 用了 AI 辅助（写代码、写文档、查资料）就在 `docs/AI_USAGE.md` 里记一笔：
  做了什么、你检查和修改了什么。
- **复用别人的代码要记录来源。** 写进 `docs/SOURCES.md`：出处、版本或提交号、许可证、改了哪些地方。

## 代码习惯

- 文本文件一律 UTF-8，读写时显式写 `encoding="utf-8"`；路径用 `pathlib`。
- **场景的世界 YAML 和 `requirements.txt` 只能有 ASCII 字符**（IR-SIM 和 pip 在中文 Windows 上按 GBK 读它们），
  中文说明写在 meta.json 的 `notes` 里。用 `nav.scene_io.write_scene` 生成就不会出问题。
- 调用 `irsim.make()` 传绝对路径；批量实验用 `headless=True`。一般不需要直接调用它，
  用 `nav.runner.run_episode` 或 `nav.env_wrapper.NavEnv`。
- Windows 的多进程是 spawn 方式：脚本入口要有 `if __name__ == "__main__":`，
  交给进程池的函数要定义在模块顶层。
- 图里的文字用英文（中文字体在别人电脑和 CI 上不一定有）。
- 控制器必须是确定性的，只能读 `obs`。要用随机数就在 `reset()` 里用固定种子。
- 新功能尽量带一个测试；修 bug 先写一个能复现它的测试。

## 提 PR 时的检查清单

PR 模板里有，这里再列一遍：

- [ ] 关联了 Issue
- [ ] 本地 `pytest -q` 通过
- [ ] 没有改动别人模块的接口
- [ ] AI 使用情况已记录到 `docs/AI_USAGE.md`
