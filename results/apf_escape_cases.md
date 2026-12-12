# APF 改进成功案例

轨迹与 debug 文件保留在本地 results/，不提交 Git。

## random_tune_1000

类型：random；G0：timeout。

| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |
|---|---|---:|---:|---:|---|---|
| G0 | timeout | 4.1625 | — | 0.3809 | [npz](apf_escape_g0/traj/e0005_g0_random_tune_1000_0.npz) | [jsonl](apf_escape_g0/traj/e0005_g0_random_tune_1000_0.debug.jsonl) |
| G2 | success | 35.762 | 48.0 | 0.3292 | [npz](apf_escape_g2/traj/e0005_g2_random_tune_1000_0.npz) | [jsonl](apf_escape_g2/traj/e0005_g2_random_tune_1000_0.debug.jsonl) |
| G4 | success | 35.7358 | 49.5 | 0.3292 | [npz](apf_escape_g4/traj/e0005_g4_random_tune_1000_0.npz) | [jsonl](apf_escape_g4/traj/e0005_g4_random_tune_1000_0.debug.jsonl) |
G2 debug：停滞 1 次，逃逸 2 次，模式切换 4 次。
G2 模式序列（步:模式/侧）：`0:NORMAL/- → 128:ESCAPE_LEFT/left → 228:ESCAPE_RIGHT/right → 328:RECOVER/right → 348:NORMAL/-`

## random_tune_1001

类型：random；G0：timeout。

| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |
|---|---|---:|---:|---:|---|---|
| G0 | timeout | 10.9382 | — | 0.3386 | [npz](apf_escape_g0/traj/e0006_g0_random_tune_1001_0.npz) | [jsonl](apf_escape_g0/traj/e0006_g0_random_tune_1001_0.debug.jsonl) |
| G2 | success | 23.0775 | 27.8 | 0.3386 | [npz](apf_escape_g2/traj/e0006_g2_random_tune_1001_0.npz) | [jsonl](apf_escape_g2/traj/e0006_g2_random_tune_1001_0.debug.jsonl) |
| G4 | success | 23.0775 | 27.8 | 0.3386 | [npz](apf_escape_g4/traj/e0006_g4_random_tune_1001_0.npz) | [jsonl](apf_escape_g4/traj/e0006_g4_random_tune_1001_0.debug.jsonl) |
G2 debug：停滞 1 次，逃逸 1 次，模式切换 3 次。
G2 模式序列（步:模式/侧）：`0:NORMAL/- → 142:ESCAPE_RIGHT/right → 173:RECOVER/right → 193:NORMAL/-`

## random_tune_1002

类型：random；G0：timeout。

| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |
|---|---|---:|---:|---:|---|---|
| G0 | timeout | 13.2702 | — | 0.3343 | [npz](apf_escape_g0/traj/e0007_g0_random_tune_1002_0.npz) | [jsonl](apf_escape_g0/traj/e0007_g0_random_tune_1002_0.debug.jsonl) |
| G2 | success | 28.3488 | 39.9 | 0.3343 | [npz](apf_escape_g2/traj/e0007_g2_random_tune_1002_0.npz) | [jsonl](apf_escape_g2/traj/e0007_g2_random_tune_1002_0.debug.jsonl) |
| G4 | success | 28.352 | 39.9 | 0.3343 | [npz](apf_escape_g4/traj/e0007_g4_random_tune_1002_0.npz) | [jsonl](apf_escape_g4/traj/e0007_g4_random_tune_1002_0.debug.jsonl) |
G2 debug：停滞 1 次，逃逸 1 次，模式切换 3 次。
G2 模式序列（步:模式/侧）：`0:NORMAL/- → 239:ESCAPE_RIGHT/right → 311:RECOVER/right → 331:NORMAL/-`

## u_shape_tune_1000

类型：u_shape；G0：timeout。

| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |
|---|---|---:|---:|---:|---|---|
| G0 | timeout | 9.5502 | — | 0.3415 | [npz](apf_escape_g0/traj/e0010_g0_u_shape_tune_1000_0.npz) | [jsonl](apf_escape_g0/traj/e0010_g0_u_shape_tune_1000_0.debug.jsonl) |
| G2 | success | 32.23 | 41.7 | 0.3415 | [npz](apf_escape_g2/traj/e0010_g2_u_shape_tune_1000_0.npz) | [jsonl](apf_escape_g2/traj/e0010_g2_u_shape_tune_1000_0.debug.jsonl) |
| G4 | success | 32.23 | 41.7 | 0.3415 | [npz](apf_escape_g4/traj/e0010_g4_u_shape_tune_1000_0.npz) | [jsonl](apf_escape_g4/traj/e0010_g4_u_shape_tune_1000_0.debug.jsonl) |
G2 debug：停滞 1 次，逃逸 2 次，模式切换 4 次。
G2 模式序列（步:模式/侧）：`0:NORMAL/- → 134:ESCAPE_RIGHT/right → 234:ESCAPE_LEFT/left → 334:RECOVER/left → 354:NORMAL/-`

## u_shape_tune_1001

类型：u_shape；G0：timeout。

| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |
|---|---|---:|---:|---:|---|---|
| G0 | timeout | 8.3958 | — | 0.3583 | [npz](apf_escape_g0/traj/e0011_g0_u_shape_tune_1001_0.npz) | [jsonl](apf_escape_g0/traj/e0011_g0_u_shape_tune_1001_0.debug.jsonl) |
| G2 | success | 35.606 | 48.2 | 0.3583 | [npz](apf_escape_g2/traj/e0011_g2_u_shape_tune_1001_0.npz) | [jsonl](apf_escape_g2/traj/e0011_g2_u_shape_tune_1001_0.debug.jsonl) |
| G4 | success | 35.606 | 48.2 | 0.3583 | [npz](apf_escape_g4/traj/e0011_g4_u_shape_tune_1001_0.npz) | [jsonl](apf_escape_g4/traj/e0011_g4_u_shape_tune_1001_0.debug.jsonl) |
G2 debug：停滞 1 次，逃逸 2 次，模式切换 4 次。
G2 模式序列（步:模式/侧）：`0:NORMAL/- → 142:ESCAPE_RIGHT/right → 242:ESCAPE_LEFT/left → 342:RECOVER/left → 362:NORMAL/-`

## u_shape_tune_1004

类型：u_shape；G0：timeout。

| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |
|---|---|---:|---:|---:|---|---|
| G0 | timeout | 9.6382 | — | 0.3433 | [npz](apf_escape_g0/traj/e0014_g0_u_shape_tune_1004_0.npz) | [jsonl](apf_escape_g0/traj/e0014_g0_u_shape_tune_1004_0.debug.jsonl) |
| G2 | success | 27.6134 | 36.4 | 0.3433 | [npz](apf_escape_g2/traj/e0014_g2_u_shape_tune_1004_0.npz) | [jsonl](apf_escape_g2/traj/e0014_g2_u_shape_tune_1004_0.debug.jsonl) |
| G4 | success | 27.6134 | 36.4 | 0.3433 | [npz](apf_escape_g4/traj/e0014_g4_u_shape_tune_1004_0.npz) | [jsonl](apf_escape_g4/traj/e0014_g4_u_shape_tune_1004_0.debug.jsonl) |
G2 debug：停滞 1 次，逃逸 2 次，模式切换 4 次。
G2 模式序列（步:模式/侧）：`0:NORMAL/- → 144:ESCAPE_LEFT/left → 244:ESCAPE_RIGHT/right → 264:RECOVER/right → 284:NORMAL/-`
