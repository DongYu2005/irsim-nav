测试集：由 nav.scenes.generator 生成（浩文），split=test，三类场景各 10 个。只用来跑主实验和参数实验，不能用来调参。
生成方式：`python scripts/make_scenes.py --split test`（种子 0~9，三类各 10 个；`overview.png` 是总览图）。采样规则见 `src/nav/scenes/generator.py` 的 `generate()` 说明。
