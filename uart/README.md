# uart

STM32F103C8T6 串口（USART1）收发例程，使用 STM32CubeMX / STM32CubeIDE 生成的 HAL 库工程。

## 硬件与配置

| 项目 | 说明 |
| --- | --- |
| MCU | STM32F103C8T6（Cortex-M3，LQFP48） |
| 时钟 | HSI 8 MHz，未启用 PLL，SYSCLK = 8 MHz |
| 串口 | USART1 异步模式，**115200 8N1**，无硬件流控 |
| TX / RX | PA9 / PA10（RX 内部上拉） |
| LED | PC13，开漏输出，上电初始电平为高 |
| 调试口 | SWD（PA13 / PA14） |

## 程序行为

上电初始化完成后，先通过 USART1 依次发送：

1. 单字节 `0x5A`
2. 字节数组 `{1, 2, 3, 4, 5}`
3. 字符 `'a'`
4. 字符串 `"hello world"`

随后进入主循环，每次阻塞接收 1 字节：

- 收到 `'0'`（0x30）→ `PC13` 输出高电平
- 收到其它任意字节 → `PC13` 输出低电平

> 提示：Blue Pill 板载 LED 接在 PC13 且为低电平点亮，因此上面的逻辑与 LED 亮灭方向相反；如需按 LED 直观控制，把两个分支的 `SET` / `RESET` 对调即可。

## 目录结构

```
Core/            用户代码（main.c、中断、时钟、启动文件）
Drivers/         STM32F1xx HAL 驱动与 CMSIS
Debug/           编译产物（已加入 .gitignore，不纳入版本控制）
uart.ioc         STM32CubeMX 工程配置
STM32F103C8TX_FLASH.ld   链接脚本
.cproject / .project     STM32CubeIDE 工程文件
```

## 构建与烧录

1. 用 **STM32CubeIDE** 打开工程目录（`File > Open Projects from File System`）。
2. `Project > Build All` 编译；产物位于 `Debug/uart.elf`。
3. 用 ST-Link 连接 SWD，`Run > Debug` 烧录。

工程由 STM32CubeMX 6.15.0 + STM32Cube FW_F1 V1.8.7 生成，重新生成代码时请保留 `/* USER CODE BEGIN */` 与 `/* USER CODE END */` 之间的内容。

## 许可证

`Drivers/` 下的 STM32 HAL / CMSIS 代码版权归 STMicroelectronics 所有，遵循各自目录中的 `LICENSE.txt`。
