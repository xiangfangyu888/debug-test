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

上电初始化完成后启动两路 PWM，进入主循环：读取 5 路传感器电平，按固定档位表设置左右轮方向与速度。

| 传感器状态（左→右） | 含义 | 左轮 / 右轮（TIM1 比较值） |
| --- | --- | --- |
| `1 1 0 1 1` | 中间压线，直行 | 500 / 540（并置 `start = 1`） |
| `1 0 1 1 1` | 黑线偏左（仅 1 号压线） | 400 / 640 |
| `0 0 1 1 1` | 左两路压线 | 300 / 740 |
| `0 1 1 1 1` | 仅最左压线 | 300 / 800 |
| `1 1 1 0 1` | 黑线偏右 | 600 / 440 |
| `1 1 1 0 0` | 偏右更多 | 700 / 340 |
| `1 1 1 1 0` | 最右压线 | 800 / 340 |
| `0 0 0 0 0` | 全黑且已起跑 | 0 / 0 停车 |
| 其它 | 兜底 | 400 / 440 |

`1` = 白底（高电平），`0` = 压黑线（低电平）。速度值越大越快，比较值 999 对应 100% 占空比。

## 循迹算法升级模块（`Core/Inc/tracking.h`）

`tracking.h` 里实现了**加权求位置偏差 + 比例(P)控制**算法，用来替代上面那张固定档位表
（连续调节、不会在档位之间跳变），目前**尚未接入 `main.c`**，属于独立模块。

算法：

1. 5 个探头权重从左到右为 `-2 -1 0 +1 +2`，只有压线的探头参与计算；
2. 位置偏差 `pos = Σ(wᵢ × 压线ᵢ) / Σ(压线ᵢ) × 100`，范围 −200（线在最左）~ +200（线在最右），0 为正中间；
3. 比例控制 `steer = Kp × pos / 100`；
4. 差速输出 `左轮 = 520 − 20 + steer`、`右轮 = 520 + 20 − steer`（`pos > 0` 表示线偏右，车向右修正）；
5. 丢线时短时间沿用上次偏差保持转向，超过 300 ms 停车。

可调参数都在 `tracking.h` 顶部：`TRACK_KP`、`TRACK_BASE_SPEED`、`TRACK_MOTOR_BIAS`、
`TRACK_STEER_LIMIT`、`TRACK_LINE_LOST_LIMIT`、`TRACK_LOOP_MS`。

接入方法：

1. 在 `main.c` 的 `/* USER CODE BEGIN Includes */` 中加入 `#include "tracking.h"`；
2. 在循环前定义 `TrackState_t track_state = {0};`、`uint8_t sensor_raw[5];`、`int16_t left_pwm, right_pwm;`；
3. 循环里依次 `for` 采样 PA0~PA4 → `Track_Update(&track_state, sensor_raw, &left_pwm, &right_pwm);` → 按正负设置 PB0/PB1、PB10/PB11 方向并把绝对值写入 `__HAL_TIM_SET_COMPARE`。

该模块是纯 C 实现、不依赖 HAL，可在 PC 上用 gcc 直接编译做回归测试。

## 目录结构

```
Core/            用户代码（main.c、tracking.h、中断、时钟、启动文件）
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
