# 遥控小车（remote car）说明

STM32F103C8T6 + L298N + 蓝牙串口模块（HC-05/HC-06，USART1 9600 8N1）的遥控小车。
本工程在原 CubeMX 空工程基础上修复了编译错误，并新增了电机驱动、串口接收和完整的
遥控状态机，可以实现：**前进、后退、左转、右转、停止**。

---

## 1. 修复的问题

| 位置 | 原问题 | 修复方式 |
| --- | --- | --- |
| `Core/Src/main.c` | 在 `main()` 函数内部定义 `HAL_UART_RxCpltCallback()`（嵌套函数），HAL 实际不会调用它，且导致括号错位 | 回调移到 `Core/Src/remote.c`，作为普通的 HAL 弱函数重定义 |
| `Core/Src/main.c` | 多了一个 `}`，`main()` 被提前结束，`while(1)` 落在文件作用域，编译报 `expected identifier before 'while'` | 重写 `main()` 结构，恢复正确的括号层次 |
| `Core/Src/main.c` | 接收变量 `uint8_t data` 是局部变量，却在中断回调里使用 | 改为 `remote.c` 中的静态变量 + 32 字节环形缓冲区 |
| `Core/Src/remote.c` | 原代码只在接收成功时重新开启 `HAL_UART_Receive_IT()`，一旦串口溢出（ORE）接收会永久停止 | 增加 `HAL_UART_ErrorCallback()`，清错误标志后重新开启接收 |
| —— | 没有任何电机驱动代码，四个命令分支都是空的 | 新增 `motor.c/.h`，用 L298N 的 4 个方向脚 + 2 路 PWM 驱动左右轮 |
| —— | 没有状态机，字符与动作混在一个 `switch` 里 | 新增 `car_fsm.c/.h`，状态、事件、状态迁移和电机输出分离 |

## 2. 目录结构

```
remote car/
├── Core/
│   ├── Inc/
│   │   ├── car_fsm.h      状态机接口、状态/事件定义、速度与保护参数
│   │   ├── motor.h        电机驱动接口
│   │   └── remote.h       串口接收接口
│   └── Src/
│       ├── main.c         初始化 + 主循环（解析命令 → 投递事件 → 回传状态）
│       ├── car_fsm.c      状态迁移与电机输出
│       ├── motor.c        L298N 方向 + TIM3 PWM
│       └── remote.c       USART1 中断接收 + 环形缓冲区
├── tests/                 电脑端状态机单元测试（gcc 运行，无需硬件）
└── ...
```

## 3. 硬件接线

### 3.1 蓝牙模块（USART1）

| STM32 | 蓝牙模块 |
| --- | --- |
| PA9（USART1_TX） | RXD |
| PA10（USART1_RX） | TXD |
| 5V（或 3.3V，按模块要求） | VCC |
| GND | GND |

> HC-05/HC-06 出厂默认波特率通常是 9600，与工程中 `huart1.Init.BaudRate = 9600` 一致。
> 若模块已改为其它波特率，请同步修改 `MX_USART1_UART_Init()`。

### 3.2 L298N 电机驱动

| L298N | STM32 | 说明 |
| --- | --- | --- |
| IN1 | PB0 | 左电机方向 1 |
| IN2 | PB1 | 左电机方向 2 |
| ENA | PA6 | 左电机 PWM（TIM3_CH1） |
| IN3 | PB10 | 右电机方向 1 |
| IN4 | PB11 | 右电机方向 2 |
| ENB | PA7 | 右电机 PWM（TIM3_CH2） |
| GND | GND | **必须与单片机共地** |

- 如果 ENA/ENB 已经用跳线帽接到 5V，则 PA6/PA7 可以不接，电机全速运行，方向控制仍然有效。
- 原 `car` 工程使用 PA8/PA9（TIM1_CH1/CH2）输出 PWM，但 `remote car` 的 PA9 是
  USART1_TX，会冲突，因此本工程改用 **TIM3_CH1/CH2（PA6/PA7）**。
- 引脚定义集中在 `Core/Src/motor.c` 顶部的宏里，换成别的引脚只需要改那几行。
- 如果发现某个轮子方向相反，把 `Motor_Set()` 中对应侧 `forward_in1_high` 的 1/0 对调即可。

### 3.3 供电

L298N 的 12V/电机电源与 STM32 的 5V 供电请按实际电池配置接好，并确保共地。
调试时建议先把小车架起来，确认四个方向都正确后再落地。

## 4. 通信协议

USART1，9600 8N1，每收到一个字符执行一次动作（大小写均可）：

| 字符 | 动作 | 状态 |
| --- | --- | --- |
| `F` / `f` | 前进 | `FORWARD` |
| `B` / `b` | 后退 | `BACKWARD` |
| `L` / `l` | 左转（原地差速） | `TURN_LEFT` |
| `R` / `r` | 右转（原地差速） | `TURN_RIGHT` |
| `S` / `s` | 停止 | `STOP` |

其它字符（如 `\r`、`\n`、空格）会被忽略，所以手机 APP 发送 `F\r\n` 也能正常识别。
命令是**保持型**的：收到 `F` 后小车持续前进，直到收到新的命令或 `S`。

## 5. 状态机

```
                  F / B / L / R（任意运动命令）
     STOP ──────────────────────────────────────► FORWARD
       ▲                                          BACKWARD
       │                                          TURN_LEFT
       │                                          TURN_RIGHT
       │                 （四个运动状态之间可直接互相切换）
       └──────────────── S / LINK_LOST ───────────┘
```

- 状态和电机输出的对应关系集中在 `car_fsm.c` 的 `s_state_output` 表中：
  - 前进：左右轮同速正转；
  - 后退：左右轮同速反转；
  - 左转：左轮反转、右轮正转（原地差速）；
  - 右转：左轮正转、右轮反转（原地差速）；
  - 停止：方向脚全低、PWM=0，电机滑行停止。
- 连续收到同一个命令时不会重复刷新电机（幂等）。
- 串口回传：状态变化时通过 USART1 发送 `[CAR] FORWARD\r\n` 之类的文本，方便用
  手机蓝牙串口助手或电脑串口助手确认当前状态；不需要时把 `car_fsm.h` 里的
  `CAR_UART_FEEDBACK` 改成 0。
- 可选失联保护：把 `CAR_LINK_TIMEOUT_MS` 从 0 改成例如 1000，超过 1 秒没有收到
  有效命令会自动停车（适合“按住按键时 APP 持续发送字符”的遥控 APP）。

### 可调参数（`Core/Inc/car_fsm.h`）

| 宏 | 默认值 | 说明 |
| --- | --- | --- |
| `CAR_SPEED_FORWARD` | 600 | 前进速度（0~1000） |
| `CAR_SPEED_BACKWARD` | 500 | 后退速度 |
| `CAR_SPEED_TURN` | 500 | 转向速度 |
| `CAR_LINK_TIMEOUT_MS` | 0 | 失联保护时间，0 表示关闭 |
| `CAR_UART_FEEDBACK` | 1 | 是否通过串口回传状态 |

PWM 频率为 1kHz（8MHz / (7+1) / 1000），一般直流电机足够安静、平滑。

## 6. 编译与下载

1. 用 STM32CubeIDE 打开本工程（工作区中的 `remote car`）；
2. 右键工程 → **Refresh**（刷新出新增的 .c/.h 文件）；
3. **Project → Build Project**；
4. 用 ST-Link 下载 `Debug/remote car.elf`。

> 工程没有修改 `.ioc`：电机引脚和 TIM3 PWM 都在 `motor.c` 中自己初始化，
> 因此即使以后用 CubeMX 重新生成代码，电机驱动也不会丢失。
> 注意重新生成后要确认 `main.c` 的 USER CODE 区域仍在、`stm32f1xx_hal_conf.h` 没有被改动。

## 7. 状态机主机端测试

`tests/` 目录下有一组不需要 STM32 硬件的单元测试（需要电脑上有 `gcc`，如 MinGW）：

```powershell
powershell -ExecutionPolicy Bypass -File tests/run_tests.ps1
```

测试覆盖：初始化停车、五个命令、运动状态之间直接切换、重复命令幂等、
停车/失联保护、非法事件、字符解析。输出 `ALL TESTS PASSED` 表示通过。

## 8. 常见问题

- **小车不动**：先确认 L298N 的电源和共地；确认 ENA/ENB 是否接了 PA6/PA7 或跳线到 5V；
  用串口助手确认发送的字符是 F/B/L/R/S，且 HC-05 波特率是 9600。
- **方向反了**：对调该侧的两个方向脚接线，或修改 `motor.c` 中 `forward_in1_high` 参数。
- **蓝牙断开后小车还在跑**：把 `CAR_LINK_TIMEOUT_MS` 设为 1000 开启失联保护。
- **手机 APP 只发一次字符就松开**：保持型逻辑下小车会继续走，发送 S 即可停车；
  如果希望松开按键自动停，请使用“按住持续发送”的 APP 并开启失联保护。
