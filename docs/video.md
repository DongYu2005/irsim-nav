# 演示视频（Issue #13，约 3 分钟，12/22）

素材全部从实验结果回放生成（`scripts/make_clip.py`，不重新仿真），画面里的文字是英文，旁白 / 字幕用中文。视频文件不进仓库，放网盘后把链接贴在 #13。

## 分镜

| 段 | 时长 | 内容（对应验收项） | 素材 |
|---|---|---|---|
| 1 | 0:00–0:20 | 题目、场地和小车约束、三类场景 | `scenes/test/overview.png` 截图 + 字幕 |
| 2 | 0:20–0:50 | **正常运行**：一个方法顺利完成随机障碍场景 | 主实验里成功、路径短的 random 场景，单面板 |
| 3 | 0:50–1:50 | **两种方法对比**：APF vs DWA 并排，三类场景各一段 | 每类挑一个"两种方法结果不同"的场景，双面板 |
| 4 | 1:50–2:30 | **失败或恢复案例**：U 形里基础 APF 卡住 vs 加停滞逃逸后绕出 | 津宁的改进消融（`apf_escape`，G0 全关 vs G2 只开 `use_escape`），双面板；最好挑一个 debug.jsonl 里有 ESCAPE 模式切换的场景。没有就用主实验里的超时案例 |
| 5 | 2:30–2:50 | 参数实验：同一场景三个参数水平并排 | `results/param`，三面板 |
| 6 | 2:50–3:00 | 结论一句话 + 多车扩展预告（可选） | 东格的多车结果，一段即可 |

## 生成步骤（主实验跑完后）

```powershell
# 1. 看每个场景各方法的结果，挑素材
python scripts/make_clip.py --results results/main --list

# 2. 导出并排对比（label 就是 run_id 中间那段，一般是方法名）
python scripts/make_clip.py --results results/main --scene u_shape_test_003 --labels apf dwa --titles APF DWA --out clips/cmp_u.mp4

# 3. 超时的回合很长，只播放前 60 s；倍速默认 4，可以用 --speed 调
python scripts/make_clip.py --results results/main --scene narrow_test_004 --labels apf dwa --out clips/cmp_n.mp4 --max-time 60

# 4. 参数实验三面板
python scripts/make_clip.py --results results/param --scene random_test_002 --out clips/param.mp4
```

- `traj/` 不进仓库，要在跑实验的那台电脑上导出（或者把 `results/<exp>/traj/` 拷过来）。
- `.mp4` 需要 ffmpeg；没有就输出 `.gif`。
- 片段剪辑、加字幕用任意剪辑软件（剪映等）即可。
