# 循迹/控制逻辑 PC 端验证工程（不属于 STM32 固件，不会被 CubeIDE 编译）

没有 ARM 工具链 / 实车时，用 PC 验证 main.c 的控制逻辑。
（原六边形算法 `hexagon.h` 及其 host 测试已移除，等简化版接入后再补测试。）

## 文件

| 文件 | 说明 |
|---|---|
| `gen_hex_seq.py` / `hex_seq.h` | 按赛道几何生成的六边形入口/出口掩码序列（简化版算法接入后可复用） |
| `car_sim.py` | 差速运动学闭环仿真：可整圈或指定起点跑单个元素，输出轨迹图与事件 |
| `corner_exp.py`、`finish_exp.py`、`verify_far_gate.py`、`verify_final34.py` | 各修复项（角点冷却 / 终点 / Kd 限幅 / 远探头门）的验证脚本 |
| `SIM_REPORT.md` | 闭环仿真发现的问题清单（修复前） |
| `SIM_AFTER_FIXES.md` | 各项修复内容与修复后的仿真数据 |
| `SIM_22MM_DIAGNOSIS.md` | 22mm 间距/1cm 高度下“误停、直角弯脱线、进不了六边形”的专项仿真分析 |
| `sim_current.py` / `mask_sweep.py` / `sim_turn_tune.py` / `sim_sensor_offset.py` | 上述分析的可复现脚本 |

## 运行方法

需要 PC 上的 gcc（如 MinGW-w64）；画轨迹图需要 Pillow。

### 闭环仿真

```powershell
cd "C:\Users\123\stm32 project\car_track_verify"
python car_sim.py --kv 1.0 --wheelbase 110 --kd 1800 --tag lap --maxtime 60 --render
python car_sim.py --sx 900 --sy 610 --sh 0 --tag hexA --maxtime 25 --render
```

参数说明：`--sx/--sy/--sh` 起点与朝向（度），`--kv/--wheelbase` 车模参数，
`--kp/--kd/--dclamp` 控制参数，`--render` 输出 `traj_<tag>.png`。