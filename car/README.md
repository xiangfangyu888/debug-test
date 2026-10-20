# car

STM32F103C8T6 五路循迹小车，使用 STM32CubeMX / STM32CubeIDE 生成的 HAL 库工程。

## 硬件与配置

| 项目 | 说明 |
| --- | --- |
| MCU | STM32F103C8T6（Cortex-M3，LQFP48） |
| 时钟 | HSI 8 MHz，未启用 PLL，SYSCLK = 8 MHz |
| 循迹传感器 | 5 路灰度/红外探头，左→右接 **PA0 / PA1 / PA2 / PA3 / PA4**，输入上拉，**低电平 = 压到黑线** |
| 电机方向 | 左电机 PB0 / PB1，右电机 PB10 / PB11（推挽输出） |
| 电机调速 | TIM1_CH1(PA8) → 左轮，TIM1_CH2(PA9) → 右轮；PSC = 7、ARR = 999，比较值 0 ~ 999 |
| PWM 频率 | 计数时钟 8 MHz / 8 = 1 MHz，PWM ≈ 1 kHz |
| 控制周期 | 主循环 `HAL_Delay(10)`，约 100 Hz |
| 调试口 | SWD（PA13 / PA14） |

## 程序行为

上电启动两路 PWM 后进入 100Hz 主循环：读 5 路传感器 → 加权求偏差 → P/D 循迹，
并按状态机处理直线/直角弯/丢线/终点。

- 偏差：压线探头权重 -2…+2；全黑/同侧三黑单独处理；短时全白按 0（直行，避免盲转画龙）；
- 循迹：`steer = Kp*error + Kd*derivative`，差速输出并做电机死区补偿；
- 直角弯：两相邻压线 + 冷却 250ms + 稳定线计数 + 远探头门，定时差速转弯（默认 350/50、上限 700ms）；
- 十字：宽黑直行通过（误差本身接近 0，不另加直行锁）；
- 终点：连续全白 150ms 停车；终点武装暂时停用（原由“第 2 个六边形入口”触发，
  等简化版六边形判断接回），目前仅保留 3s 超长全白的脱线保护。

## 六边形（暂时移除，待简化版接入）

原来的 `hexagon.h`（5 帧取 3 + IDLE/PRE/ENTER/LOOP/REARM 五状态，约 390 行）已整体删除，
main.c 里对应的入口/出口/顶点/终点武装代码也已移除。下一步用简化算法重新接入，思路：

- 入口：先看到右侧外脉冲 `0x14`，再连续 2 帧右侧内脉冲 `0x0C`（且入环前有稳定单线）→ 右转进入；
- 出口：连续 2 帧左侧收拢 `0x05/0x06` → 回到主线；
- 只保留 `in_hex` 标志 + 冷却 + 超时，顶点仍强制右转，约 30~60 行。

## 目录结构

```
Core/            用户代码（main.c、中断、时钟、启动文件）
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