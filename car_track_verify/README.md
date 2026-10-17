# 循迹/控制逻辑 PC 端验证工程（不属于 STM32 固件，不会被 CubeIDE 编译）

没有 ARM 工具链 / 实车时，用 PC 验证 [hexagon.h](../car/Core/Inc/hexagon.h) 和 main.c 的控制逻辑。

## 文件

| 文件 | 说明 |
|---|---|
| `host_hex_test.c` | 六边形模块回归测试：入口触发、弯道/十字不误触发、6% 逐通道抖动、入口→绕行→出口→重新武装 |
| `gen_hex_seq.py` / `hex_seq.h` | 按赛道几何（3200×2400、线宽 18mm、探头间距 22mm）生成测试序列 |
| `car_sim.py` | 差速运动学闭环仿真：可整圈或指定起点跑单个元素，输出轨迹图与事件 |
| `corner_exp.py`、`finish_exp.py`、`verify_far_gate.py`、`verify_final34.py`、`trace_hexentry.py` | 各修复项（角点冷却 / 终点 / Kd 限幅 / 远探头门 / 六边形入口）的验证脚本 |
| `SIM_REPORT.md` | 闭环仿真发现的问题清单（修复前） |
| `SIM_AFTER_FIXES.md` | 各项修复内容与修复后的仿真数据 |

## 运行方法

需要 PC 上的 gcc（如 MinGW-w64）；画轨迹图需要 Pillow。

### 六边形模块测试

```powershell
cd "C:\Users\123\stm32 project\car_track_verify"
gcc -std=gnu11 -Wall -Wextra -I. -I"..\car\Core\Inc" host_hex_test.c -o host_hex_test.exe
.\host_hex_test.exe
```

通过时最后一行：`=== 结果：34 项检查，0 项失败 ===`（退出码 0）。

### 闭环仿真

```powershell
cd "C:\Users\123\stm32 project\car_track_verify"
python car_sim.py --kv 1.0 --wheelbase 110 --kd 1800 --tag lap --maxtime 60 --render
python car_sim.py --sx 900 --sy 610 --sh 0 --tag hexA --maxtime 25 --render
```

参数说明：`--sx/--sy/--sh` 起点与朝向（度），`--kv/--wheelbase` 车模参数，
`--kp/--kd/--dclamp` 控制参数，`--render` 输出 `traj_<tag>.png`。