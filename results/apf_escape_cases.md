# APF 改进成功案例

轨迹与 debug 文件保留在本地 results/，不提交 Git。

## narrow_tune_1000

类型：narrow；G0：timeout。

| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |
|---|---|---:|---:|---:|---|---|
| G0 | timeout | 9.3283 | — | 0.3504 | [npz](apf_escape_g0/traj/e0000_g0_narrow_tune_1000_0.npz) | [jsonl](apf_escape_g0/traj/e0000_g0_narrow_tune_1000_0.debug.jsonl) |
| G2 | timeout | 82.9744 | — | 0.3504 | [npz](apf_escape_g2/traj/e0000_g2_narrow_tune_1000_0.npz) | [jsonl](apf_escape_g2/traj/e0000_g2_narrow_tune_1000_0.debug.jsonl) |
| G3 | success | 25.3461 | 30.9 | 0.1677 | [npz](apf_escape_g3/traj/e0000_g3_narrow_tune_1000_0.npz) | [jsonl](apf_escape_g3/traj/e0000_g3_narrow_tune_1000_0.debug.jsonl) |
| G4 | success | 25.3461 | 30.9 | 0.1677 | [npz](apf_escape_g4/traj/e0000_g4_narrow_tune_1000_0.npz) | [jsonl](apf_escape_g4/traj/e0000_g4_narrow_tune_1000_0.debug.jsonl) |
G2 debug：停滞 4 次，逃逸 8 次，模式切换 14 次。
G2 模式序列（步:模式/侧）：`0:NORMAL/- → 146:ESCAPE_LEFT/left → 246:ESCAPE_RIGHT/right → 346:RECOVER/right → 366:NORMAL/- → 435:ESCAPE_LEFT/left → 535:ESCAPE_RIGHT/right → 635:RECOVER/right → ... → 924:RECOVER/right → 944:NORMAL/- → 1028:ESCAPE_LEFT/left → 1128:ESCAPE_RIGHT/right`
G3 门洞：检测 1 次，穿越 1 次，锁定 0 次。
G4 门洞：检测 1 次，穿越 1 次，锁定 0 次。

## narrow_tune_1001

类型：narrow；G0：timeout。

| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |
|---|---|---:|---:|---:|---|---|
| G0 | timeout | 10.3646 | — | 0.3352 | [npz](apf_escape_g0/traj/e0001_g0_narrow_tune_1001_0.npz) | [jsonl](apf_escape_g0/traj/e0001_g0_narrow_tune_1001_0.debug.jsonl) |
| G2 | timeout | 72.5161 | — | 0.3352 | [npz](apf_escape_g2/traj/e0001_g2_narrow_tune_1001_0.npz) | [jsonl](apf_escape_g2/traj/e0001_g2_narrow_tune_1001_0.debug.jsonl) |
| G3 | success | 17.8719 | 21.3 | 0.2207 | [npz](apf_escape_g3/traj/e0001_g3_narrow_tune_1001_0.npz) | [jsonl](apf_escape_g3/traj/e0001_g3_narrow_tune_1001_0.debug.jsonl) |
| G4 | success | 17.8719 | 21.3 | 0.2207 | [npz](apf_escape_g4/traj/e0001_g4_narrow_tune_1001_0.npz) | [jsonl](apf_escape_g4/traj/e0001_g4_narrow_tune_1001_0.debug.jsonl) |
G2 debug：停滞 5 次，逃逸 10 次，模式切换 20 次。
G2 模式序列（步:模式/侧）：`0:NORMAL/- → 175:ESCAPE_LEFT/left → 275:ESCAPE_RIGHT/right → 320:RECOVER/right → 340:NORMAL/- → 393:ESCAPE_LEFT/left → 493:ESCAPE_RIGHT/right → 539:RECOVER/right → ... → 1005:ESCAPE_LEFT/left → 1105:ESCAPE_RIGHT/right → 1151:RECOVER/right → 1171:NORMAL/-`
G3 门洞：检测 1 次，穿越 1 次，锁定 0 次。
G4 门洞：检测 1 次，穿越 1 次，锁定 0 次。

## narrow_tune_1003

类型：narrow；G0：timeout。

| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |
|---|---|---:|---:|---:|---|---|
| G0 | timeout | 13.883 | — | 0.3345 | [npz](apf_escape_g0/traj/e0003_g0_narrow_tune_1003_0.npz) | [jsonl](apf_escape_g0/traj/e0003_g0_narrow_tune_1003_0.debug.jsonl) |
| G2 | timeout | 79.204 | — | 0.3271 | [npz](apf_escape_g2/traj/e0003_g2_narrow_tune_1003_0.npz) | [jsonl](apf_escape_g2/traj/e0003_g2_narrow_tune_1003_0.debug.jsonl) |
| G3 | success | 21.5063 | 26.4 | 0.2606 | [npz](apf_escape_g3/traj/e0003_g3_narrow_tune_1003_0.npz) | [jsonl](apf_escape_g3/traj/e0003_g3_narrow_tune_1003_0.debug.jsonl) |
| G4 | success | 21.5063 | 26.4 | 0.2606 | [npz](apf_escape_g4/traj/e0003_g4_narrow_tune_1003_0.npz) | [jsonl](apf_escape_g4/traj/e0003_g4_narrow_tune_1003_0.debug.jsonl) |
G2 debug：停滞 4 次，逃逸 8 次，模式切换 14 次。
G2 模式序列（步:模式/侧）：`0:NORMAL/- → 206:ESCAPE_LEFT/left → 306:ESCAPE_RIGHT/right → 406:RECOVER/right → 426:NORMAL/- → 507:ESCAPE_LEFT/left → 607:ESCAPE_RIGHT/right → 707:RECOVER/right → ... → 1008:RECOVER/right → 1028:NORMAL/- → 1096:ESCAPE_LEFT/left → 1196:ESCAPE_RIGHT/right`
G3 门洞：检测 1 次，穿越 1 次，锁定 0 次。
G4 门洞：检测 1 次，穿越 1 次，锁定 0 次。

## random_tune_1000

类型：random；G0：timeout。

| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |
|---|---|---:|---:|---:|---|---|
| G0 | timeout | 4.1625 | — | 0.3809 | [npz](apf_escape_g0/traj/e0005_g0_random_tune_1000_0.npz) | [jsonl](apf_escape_g0/traj/e0005_g0_random_tune_1000_0.debug.jsonl) |
| G2 | success | 35.762 | 48.0 | 0.3292 | [npz](apf_escape_g2/traj/e0005_g2_random_tune_1000_0.npz) | [jsonl](apf_escape_g2/traj/e0005_g2_random_tune_1000_0.debug.jsonl) |
| G3 | timeout | 4.1625 | — | 0.3809 | [npz](apf_escape_g3/traj/e0005_g3_random_tune_1000_0.npz) | [jsonl](apf_escape_g3/traj/e0005_g3_random_tune_1000_0.debug.jsonl) |
| G4 | success | 35.7159 | 49.3 | 0.3292 | [npz](apf_escape_g4/traj/e0005_g4_random_tune_1000_0.npz) | [jsonl](apf_escape_g4/traj/e0005_g4_random_tune_1000_0.debug.jsonl) |
G2 debug：停滞 1 次，逃逸 2 次，模式切换 4 次。
G2 模式序列（步:模式/侧）：`0:NORMAL/- → 128:ESCAPE_LEFT/left → 228:ESCAPE_RIGHT/right → 328:RECOVER/right → 348:NORMAL/-`
G3 门洞：检测 0 次，穿越 0 次，锁定 0 次。
G4 门洞：检测 0 次，穿越 0 次，锁定 0 次。

## random_tune_1001

类型：random；G0：timeout。

| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |
|---|---|---:|---:|---:|---|---|
| G0 | timeout | 10.9382 | — | 0.3386 | [npz](apf_escape_g0/traj/e0006_g0_random_tune_1001_0.npz) | [jsonl](apf_escape_g0/traj/e0006_g0_random_tune_1001_0.debug.jsonl) |
| G2 | success | 23.0775 | 27.8 | 0.3386 | [npz](apf_escape_g2/traj/e0006_g2_random_tune_1001_0.npz) | [jsonl](apf_escape_g2/traj/e0006_g2_random_tune_1001_0.debug.jsonl) |
| G3 | timeout | 10.9382 | — | 0.3386 | [npz](apf_escape_g3/traj/e0006_g3_random_tune_1001_0.npz) | [jsonl](apf_escape_g3/traj/e0006_g3_random_tune_1001_0.debug.jsonl) |
| G4 | success | 23.0775 | 27.8 | 0.3386 | [npz](apf_escape_g4/traj/e0006_g4_random_tune_1001_0.npz) | [jsonl](apf_escape_g4/traj/e0006_g4_random_tune_1001_0.debug.jsonl) |
G2 debug：停滞 1 次，逃逸 1 次，模式切换 3 次。
G2 模式序列（步:模式/侧）：`0:NORMAL/- → 142:ESCAPE_RIGHT/right → 173:RECOVER/right → 193:NORMAL/-`
G3 门洞：检测 0 次，穿越 0 次，锁定 0 次。
G4 门洞：检测 0 次，穿越 0 次，锁定 0 次。

## random_tune_1002

类型：random；G0：timeout。

| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |
|---|---|---:|---:|---:|---|---|
| G0 | timeout | 13.2702 | — | 0.3343 | [npz](apf_escape_g0/traj/e0007_g0_random_tune_1002_0.npz) | [jsonl](apf_escape_g0/traj/e0007_g0_random_tune_1002_0.debug.jsonl) |
| G2 | success | 28.3488 | 39.9 | 0.3343 | [npz](apf_escape_g2/traj/e0007_g2_random_tune_1002_0.npz) | [jsonl](apf_escape_g2/traj/e0007_g2_random_tune_1002_0.debug.jsonl) |
| G3 | timeout | 13.2702 | — | 0.3343 | [npz](apf_escape_g3/traj/e0007_g3_random_tune_1002_0.npz) | [jsonl](apf_escape_g3/traj/e0007_g3_random_tune_1002_0.debug.jsonl) |
| G4 | success | 28.352 | 39.9 | 0.3343 | [npz](apf_escape_g4/traj/e0007_g4_random_tune_1002_0.npz) | [jsonl](apf_escape_g4/traj/e0007_g4_random_tune_1002_0.debug.jsonl) |
G2 debug：停滞 1 次，逃逸 1 次，模式切换 3 次。
G2 模式序列（步:模式/侧）：`0:NORMAL/- → 239:ESCAPE_RIGHT/right → 311:RECOVER/right → 331:NORMAL/-`
G3 门洞：检测 0 次，穿越 0 次，锁定 0 次。
G4 门洞：检测 0 次，穿越 0 次，锁定 0 次。

## u_shape_tune_1000

类型：u_shape；G0：timeout。

| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |
|---|---|---:|---:|---:|---|---|
| G0 | timeout | 9.5502 | — | 0.3415 | [npz](apf_escape_g0/traj/e0010_g0_u_shape_tune_1000_0.npz) | [jsonl](apf_escape_g0/traj/e0010_g0_u_shape_tune_1000_0.debug.jsonl) |
| G2 | success | 32.23 | 41.7 | 0.3415 | [npz](apf_escape_g2/traj/e0010_g2_u_shape_tune_1000_0.npz) | [jsonl](apf_escape_g2/traj/e0010_g2_u_shape_tune_1000_0.debug.jsonl) |
| G3 | timeout | 9.5502 | — | 0.3415 | [npz](apf_escape_g3/traj/e0010_g3_u_shape_tune_1000_0.npz) | [jsonl](apf_escape_g3/traj/e0010_g3_u_shape_tune_1000_0.debug.jsonl) |
| G4 | success | 32.23 | 41.7 | 0.3415 | [npz](apf_escape_g4/traj/e0010_g4_u_shape_tune_1000_0.npz) | [jsonl](apf_escape_g4/traj/e0010_g4_u_shape_tune_1000_0.debug.jsonl) |
G2 debug：停滞 1 次，逃逸 2 次，模式切换 4 次。
G2 模式序列（步:模式/侧）：`0:NORMAL/- → 134:ESCAPE_RIGHT/right → 234:ESCAPE_LEFT/left → 334:RECOVER/left → 354:NORMAL/-`
G3 门洞：检测 0 次，穿越 0 次，锁定 0 次。
G4 门洞：检测 0 次，穿越 0 次，锁定 0 次。

## u_shape_tune_1001

类型：u_shape；G0：timeout。

| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |
|---|---|---:|---:|---:|---|---|
| G0 | timeout | 8.3958 | — | 0.3583 | [npz](apf_escape_g0/traj/e0011_g0_u_shape_tune_1001_0.npz) | [jsonl](apf_escape_g0/traj/e0011_g0_u_shape_tune_1001_0.debug.jsonl) |
| G2 | success | 35.606 | 48.2 | 0.3583 | [npz](apf_escape_g2/traj/e0011_g2_u_shape_tune_1001_0.npz) | [jsonl](apf_escape_g2/traj/e0011_g2_u_shape_tune_1001_0.debug.jsonl) |
| G3 | timeout | 8.3958 | — | 0.3583 | [npz](apf_escape_g3/traj/e0011_g3_u_shape_tune_1001_0.npz) | [jsonl](apf_escape_g3/traj/e0011_g3_u_shape_tune_1001_0.debug.jsonl) |
| G4 | success | 35.606 | 48.2 | 0.3583 | [npz](apf_escape_g4/traj/e0011_g4_u_shape_tune_1001_0.npz) | [jsonl](apf_escape_g4/traj/e0011_g4_u_shape_tune_1001_0.debug.jsonl) |
G2 debug：停滞 1 次，逃逸 2 次，模式切换 4 次。
G2 模式序列（步:模式/侧）：`0:NORMAL/- → 142:ESCAPE_RIGHT/right → 242:ESCAPE_LEFT/left → 342:RECOVER/left → 362:NORMAL/-`
G3 门洞：检测 0 次，穿越 0 次，锁定 0 次。
G4 门洞：检测 0 次，穿越 0 次，锁定 0 次。

## u_shape_tune_1004

类型：u_shape；G0：timeout。

| 组别 | 结果 | 路径长度 | 完成时间 | 最小净空 | 轨迹 | Debug |
|---|---|---:|---:|---:|---|---|
| G0 | timeout | 9.6382 | — | 0.3433 | [npz](apf_escape_g0/traj/e0014_g0_u_shape_tune_1004_0.npz) | [jsonl](apf_escape_g0/traj/e0014_g0_u_shape_tune_1004_0.debug.jsonl) |
| G2 | success | 27.6134 | 36.4 | 0.3433 | [npz](apf_escape_g2/traj/e0014_g2_u_shape_tune_1004_0.npz) | [jsonl](apf_escape_g2/traj/e0014_g2_u_shape_tune_1004_0.debug.jsonl) |
| G3 | timeout | 9.6382 | — | 0.3433 | [npz](apf_escape_g3/traj/e0014_g3_u_shape_tune_1004_0.npz) | [jsonl](apf_escape_g3/traj/e0014_g3_u_shape_tune_1004_0.debug.jsonl) |
| G4 | success | 27.6134 | 36.4 | 0.3433 | [npz](apf_escape_g4/traj/e0014_g4_u_shape_tune_1004_0.npz) | [jsonl](apf_escape_g4/traj/e0014_g4_u_shape_tune_1004_0.debug.jsonl) |
G2 debug：停滞 1 次，逃逸 2 次，模式切换 4 次。
G2 模式序列（步:模式/侧）：`0:NORMAL/- → 144:ESCAPE_LEFT/left → 244:ESCAPE_RIGHT/right → 264:RECOVER/right → 284:NORMAL/-`
G3 门洞：检测 0 次，穿越 0 次，锁定 0 次。
G4 门洞：检测 0 次，穿越 0 次，锁定 0 次。
