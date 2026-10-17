# car

STM32F103C8T6 五路循迹小车，使用 STM32CubeMX / STM32CubeIDE 生成的 HAL 库工程。

## 硬件与配置

| 项目 | 说明 |
| --- | --- |
| MCU | STM32F103C8T6（Cortex-M3，LQFP48） |
| 时钟 | HSI 8 MHz，未启用 PLL，SYSCLK = 8 MHz |
| 循迹传感器 | 5 路灰度/红外探头，左→右接 **PA0 / PA1 / PA2 / PA3 / PA4**，输入上拉，**低电平 = 压到黑线** |
| 电机方向 | 左电机 PB0 / PB1，右电机 PB10 / PB11（推挽输出） |
| 电机调速 | TIM1_CH1(PA8) → 左轮，TIM1_CH2(PA9) → 右轮；PSC = 71、ARR = 999，比较值 0 ~ 999 |
| PWM 频率 | 计数时钟 8 MHz / 72 ≈ 111 kHz，PWM ≈ 111 Hz |
| 控制周期 | 主循环 `HAL_Delay(10)`，约 100 Hz |
| 调试口 | SWD（PA13 / PA14） |

## 程序行为

上电启动两路 PWM 后进入 100Hz 主循环：读 5 路传感器 → 加权求偏差 → P/D 循迹，
并按状态机处理直线/直角弯/丢线/终点；六边形元素交给 [hexagon.h](Core/Inc/hexagon.h) 判断。

- 偏差：压线探头权重 -2…+2；全黑/同侧三黑单独处理；短时全白沿用上次偏差；
- 循迹：`steer = Kp*error + Kd*derivative`，差速输出并做电机死区补偿；
- 直角弯：两相邻压线 + 冷却 250ms + 稳定线计数 + 远探头门，定时差速转弯；
- 十字：宽黑直行通过（误差本身接近 0，不另加直行锁）；
- 终点：第 2 个六边形入口后武装，连续全白 150ms 停车（另有 3s 脱线保护）。

## 六边形元素判断（新增功能文件 `Core/Inc/hexagon.h`）

main.c 在原有循迹/状态机结构上做了小步修改；其中六边形判断替换成了纯逻辑模块
[hexagon.h](Core/Inc/hexagon.h)（原来是单帧 `0 1 1 1 0` 判据）：

- 模块内部：每通道 5 帧取 3 去抖，状态机 `IDLE → PRE（保持直行）→ ENTER（右转入环）→ LOOP → REARM`；
- 判据用“右侧外→内收拢脉冲”识别入口、“左侧外→内”识别出口；弯道/十字不会误触发；
- main.c 里对应只加了十几行：`#include "hexagon.h"`、`HexState_t hex_state; Hex_Init(&hex_state);`、
  循环里读 5 路原始电平调用 `Hex_Update()`，收到 `HEX_EVT_ENTER` 时置 `turning=1; turn_dir=+1;`
  （东行、六边形在右侧），收到 `HEX_EVT_EXIT` 时清一下误差；
- 直角弯防自激（已实施）：main.c 新增 `TURN_COOL=250`、`corner_cool_until`、`corner_ok_cnt`；
  转弯结束后冷却 250ms，且中心线稳定 ≥2 帧才允许再次触发，避免同一角点反复触发；
- 终点判断（已实施）：原 `black_episodes>=5` 在本图永远不成立；改为第 2 个六边形入口后武装，
  连续全白 150ms 停车（另加 3 个宽黑区备份武装、3s 超长全白脱线保护）；
- Kd 限幅（已实施）：`D_CLAMP=0.05`，`Kd*derivative` 最多 ±90，消除 Kd=1800 的满舵尖峰；
- 直角弯远探头门（已实施）：进路口前 s0/s4 至少 5 帧没压线才允许拐（`CORNER_FAR_OK=5`），十字不再假拐；
- 六边形入口/顶点（已实施）：入环那一转最短 160ms、420/140，LOOP 内顶点强制右转；
- 其余循迹、TURN、丢线逻辑保持原样。

可调参数在 `hexagon.h` 顶部（`HEX_*`）；PC 端回归测试见
[../car_track_verify/host_hex_test.c](../car_track_verify/host_hex_test.c)（34 项全过，含 6% 抖动）。

## 目录结构

```
Core/            用户代码（main.c、hexagon.h、中断、时钟、启动文件）
Drivers/         STM32F1xx HAL 驱动与 CMSIS
Debug/           编译产物（已加入 .gitignore，不纳入版本控制）
car.ioc          STM32CubeMX 工程配置
STM32F103C8TX_FLASH.ld   链接脚本
.cproject / .project     STM32CubeIDE 工程文件
```

## 构建与烧录

1. 用 **STM32CubeIDE** 打开工程目录（`File > Open Projects from File System`）。
2. `Project > Build All` 编译；产物位于 `Debug/car.elf`。
3. 用 ST-Link 连接 SWD，`Run > Debug` 烧录。

工程由 STM32CubeMX 6.15.0 + STM32Cube FW_F1 V1.8.7 生成，重新生成代码时请保留
`/* USER CODE BEGIN */` 与 `/* USER CODE END */` 之间的内容。

## 许可证

`Drivers/` 下的 STM32 HAL / CMSIS 代码版权归 STMicroelectronics 所有，遵循各自目录中的 `LICENSE.txt`。