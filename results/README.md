# 实验结果

每个实验一个目录 `results/<实验名>/`，由 `scripts/run_batch.py` 生成：

- `runs.csv`、`env.json`（以及出错时的 `errors.log`）要提交；
- `traj/` 体积大，不进仓库（`results/sample/` 例外，整个提交，给分析脚本当样例）；
- **任何实验结果都不能删除，包括失败的。** 重跑同名实验用 `--overwrite`，旧结果会挪到 `results/_archive/`。

字段说明见 `docs/interface.md` 第 5、6 节。
