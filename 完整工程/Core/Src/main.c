/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 巡线小车 + OLED 菜单主程序（STM32F103C8T6）
  *
  * 引脚分配（STM32F103C8T6，LQFP48）：
  *
  *   ---- OLED 显示屏 ----
  *   PB8   I2C1_SCL    输出 → OLED SCL
  *   PB9   I2C1_SDA    双向 → OLED SDA
  *
  *   ---- 五路循迹传感器（内部上拉，低电平 = 压到黑线）----
  *   PA0   GPIO 输入   out1
  *   PA1   GPIO 输入   out2
  *   PA2   GPIO 输入   out3
  *   PA3   GPIO 输入   out4
  *   PA4   GPIO 输入   out5
  *
  *   ---- 按键（内部上拉，低电平 = 按下）----
  *   PA9   按键1   光标下移 / 切换选项
  *   PA8   按键2   光标上移
  *   PA10  按键3   进入子菜单 / 确认
  *   PB15  按键4   返回上一级 / 循迹时急停
  *
  *   ---- 电机驱动 L298N（PWM 1kHz）----
  *   PB0   GPIO 输出   L298N IN1   左轮方向 1
  *   PB1   GPIO 输出   L298N IN2   左轮方向 2
  *   PB10  GPIO 输出   L298N IN3   右轮方向 1
  *   PB11  GPIO 输出   L298N IN4   右轮方向 2
  *   PA15  TIM2_CH1    L298N ENA   左轮 PWM（调速）
  *   PB3   TIM2_CH2    L298N ENB   右轮 PWM（调速，TIM2 部分重映射）
  *
  *   ---- 其它 ----
  *   PA11  GPIO 输出   蜂鸣器（高电平响，过圈提示音）
  *   PB4   GPIO 输出   LED1
  *   PB5   GPIO 输出   LED2
   *   PB6   USART1_TX   串口调试输出 → 串口/蓝牙模块 RXD（115200）
  *   PB7   USART1_RX   串口调试输入 ← 串口/蓝牙模块 TXD
  *   PA13  SWDIO       ST-Link 数据
  *   PA14  SWCLK       ST-Link 时钟
  *
  * 说明：
  *   - 主菜单：LED 控制 / 信息显示 / 循迹 / 扩展
  *   - 循迹菜单选圈数后开始跑，跑完显示每圈用时
  *   - 电机方向脚在 MX_GPIO_Init() 的 USER CODE 区初始化，PWM 脚在 HAL_TIM_MspPostInit()
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "oled.h"
#include <string.h>
#include <stdio.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum  /*状态机*/
{
    LOST_LINE,      /*丢线*/
    LINE_FOLLOW,    /*正常沿线*/
    FINISH,         /*终点停车*/
    Hexagon_Turn,   /*六边形环岛转弯*/
    Corner_Turn     /*单个直角弯*/
} State;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 左轮、右轮正转 */
static void LeftMotor_Forward(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
}

static void RightMotor_Forward(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
}

/* 停车：两路占空比清零 */
static void Stop(void)
{
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
}

/* 电机输出：非零先加死区，再限幅到 0~999；0 保持 0 */
static void Set_Motor(int l, int r, int dead_pwm)
{
    if (l > 0) l += dead_pwm;
    if (r > 0) r += dead_pwm;
    if (l < 0) l = 0;
    if (l > 999) l = 999;
    if (r < 0) r = 0;
    if (r > 999) r = 999;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, l);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, r);
}

/* 读 5 路循迹（PA0~PA4），低电平 = 压到黑线 */
static void Read_Sensor(int s[5])
{
    int gpio_pin[5] = {GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_2, GPIO_PIN_3, GPIO_PIN_4};

    for (int i = 0; i < 5; i++)
    {
        s[i] = HAL_GPIO_ReadPin(GPIOA, gpio_pin[i]);
    }
}

/* 加权求偏差：压线探头权重 -2~+2，返回值 = 权重平均值 × 100
 * ignore_side > 0 忽略右边两路，< 0 忽略左边两路，0 全用 */
static float Calculate_Error_Side(const int s[5], int ignore_side)
{
    static const int weight[5] = {-2, -1, 0, 1, 2};
    int sum = 0, num = 0;
    int wmin = 99, wmax = -99;

    for (int i = 0; i < 5; i++)
    {
        if (ignore_side > 0 && i >= 3) continue;   /* 忽略右边两路 */
        if (ignore_side < 0 && i <= 1) continue;   /* 忽略左边两路 */
        if (s[i] == 0)
        {
            sum += weight[i];
            num++;
            if (weight[i] < wmin) wmin = weight[i];
            if (weight[i] > wmax) wmax = weight[i];
        }
    }
    if (num == 0) return 0;                        /* 全白 */
    if (num == 5) return 0;                        /* 全黑 */
    if (num >= 3 && (wmin >= 0 || wmax <= 0))
        return (float)(((wmin < 0) ? wmin : wmax) * 100);
    return (float)(sum * 100 / num);
}

/* 传感器状态显示（巡线子菜单第一项），按键4返回 */
static void Sensor_Show(void)
{
    int sensor[5] = {0};

    while (1)
    {
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
        {
            HAL_Delay(40);
            if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
            {
                return;
            }
        }

        Read_Sensor(sensor);

        OLED_Clear();
        OLED_ShowString(0, 0, "out1:");
        OLED_ShowString(0, 2, "out2:");
        OLED_ShowString(0, 4, "out3:");
        OLED_ShowString(0, 6, "out4:");
        OLED_ShowString(50, 0, "out5:");

        OLED_Number(40, 0, sensor[0]);
        OLED_Number(40, 2, sensor[1]);
        OLED_Number(40, 4, sensor[2]);
        OLED_Number(40, 6, sensor[3]);
        OLED_Number(90, 0, sensor[4]);
        OLED_Update();
    }
}

/* 循迹跑 laps 圈：base_speed/kp/kd 用“参数设置”页里保存的值，
 * 跑完显示每圈用时，按键4返回 */
static void Line_Follow_Run(int laps, int base_speed, int kp, int kd)
{
    /* ---------- 控制参数（car 工程原值） ---------- */
    int sensor[5] = {0};
    float error = 0, last_error = 0, last_valid_error = 0;
    float derivative = 0;
    int Kp = kp, Kd = kd;
    float D_FILTER = 0.25f;        /* 微分级低通（0.5 → 0.25，减轻滤波滞后） */
    float D_CLAMP  = 0.4f;         /* 微分限幅（0.2 → 0.4，避免跳半格就被削平） */
    int steer = 0;
    int MOTOR_BIAS = 20;           /* 右电机补偿（随提速同步微调 15 → 20） */
    int DEAD_PWM = 200;            /* 电机死区 */
    int BASE_SPEED = base_speed;
    int HOLD_SPEED = 240;          /* 丢线后没有方向时的直行保持速度（160 → 240） */
    int GAP_SPEED = 420;           /* 直线断路时的保持速度（同步基础速度 420） */
    int WHITE_HOLD = 10;           /* 偏出赛道/弯道漏检后全白多少帧进丢线：100ms（高速快救弯） */
    int GAP_HOLD = 45;             /* 直线断路保持帧数：450ms（提速后足够过 10cm 断路） */
    int LOST_TURN_PWM = 400;       /* 真正丢线后转向找线的速度（300 → 400） */
    State state = LINE_FOLLOW;
    int last_dir = 0;       /* -1 左 / +1 右 / 0 居中 */
    int last_dir_center_frames = 0; /* 连续居中帧数，避免 b2 单帧就把方向清掉 */
    const int LAST_DIR_CLEAR_FRAMES = 15; /* 约 150ms 连续居中后清除方向 */
    uint8_t num_cross = 0;
    uint8_t in_black = 0;
    uint32_t cross_cool_until = 0; /* 十字计次冷却时刻，防止同一路口抖动重复计 */
    uint32_t last_b0_time = 0;     /* 最近一次最左探头 b0 压黑时刻（用于允许斜压十字、排除单侧直角弯） */
    uint32_t last_b4_time = 0;     /* 最近一次最右探头 b4 压黑时刻 */
    /* ------六边形环岛------ */
    int hex_state = 0;             /* 0正常 1等切点 2入口转弯 3环内 4顶点转弯 5出口转弯 6出环回正 7冷却 */
    int hex_dir = 1;               /* +1 岛在右（右转环岛） / -1 岛在左（左转环岛） */
    int hex_step = 0;              /* 入口：1 已见外侧脉冲 2 已见内侧脉冲 */
    int hex_cue = 0;               /* 顶点信号连续帧数 */
    int hex_exit_step = 0;         /* 出口：1 已见外侧 2 已见内侧/超时，准备转弯 */
    int hex_exit_cue = 0;          /* 出口信号连续帧数 */
    int hex_hold = 0;              /* 1 = 这一帧强制直行 */
    int hex_ignore_side = 0;       /* +1 忽略右边两路，-1 忽略左边两路，0 不忽略 */
    int hex_reset_pd = 0;          /* 1 = 这一帧把 P/D 状态清零 */
    uint32_t hex_arm_time = 0;     /* 看到入口外侧脉冲的时间 */
    uint32_t hex_inner_time = 0;   /* 看到入口内侧脉冲的时间 */
    uint32_t hex_exit_time = 0;    /* 出口外侧/内侧信号的时间 */
    uint32_t hex_enter_time = 0;   /* 开始处理环岛的时间 */
    uint32_t hex_turn_start = 0;   /* 本次转弯开始时间 */
    uint32_t hex_loop_start = 0;   /* 进环时间（用于忽略主线侧探头） */
    uint32_t hex_lock_until = 0;   /* 这之前不判顶点 */
    uint32_t hex_straight_start = 0; /* 出环后低速回正的开始时间 */
    uint32_t hex_cool_start = 0;   /* 冷却开始时间 */
    int HEX_ENTRY_MS = 50;         /* 入口右转 30 度的时间（ms，配合 HEX_TURN_PWM=400：60 → 50） */
    int HEX_ENTRY_HOLD_MS = 480;   /* 内侧信号后再直行多久才开始入口转弯（ms，提速等比缩放 720 → 480） */
    int HEX_ENTRY_INNER_TIMEOUT_MS = 450;/* 等入口内侧信号的最长时间（ms，600 → 450） */
    int HEX_VERTEX_MS = 160;       /* 顶点右转 60 度的时间（ms，配合 HEX_TURN_PWM=400：200 → 160） */
    int HEX_EXIT_MS = 120;         /* 出口右转 30 度的时间（ms，配合 HEX_TURN_PWM=400：150 → 120） */
    int HEX_EXIT_HOLD_MS = 400;    /* 出口内侧信号后再直行多久（ms，提速等比缩放 600 → 400） */
    int HEX_EXIT_OUTER_MS = 150;   /* 只看到出口外侧信号时的等待上限（ms，220 → 150） */
    int HEX_EXIT_CONFIRM = 1;      /* 出口外侧/内侧连续确认帧数（2 → 1，防漏判） */
    int HEX_EXIT_MIN_MS = 2500;    /* 进环满多久后才允许识别出口（ms，提速后缩短 3500 → 2500） */
    int HEX_STRAIGHT_MS = 480;     /* 出环后强制直行时间（ms，700 → 480） */
    int HEX_EXIT_SPEED = 400;      /* 出环强制直行速度（250 → 400，与巡航同步） */
    int HEX_COOL_MS = 550;         /* 回正之后，再冷却多久才允许识别环岛（ms，800 → 550） */
    int HEX_LOCK_MS = 350;         /* 转弯后多久内不判顶点（ms，500 → 350） */
    int HEX_BLIND_MS = 260;        /* 进环后忽略主线侧探头的时间（ms，400 → 260） */
    int HEX_TIMEOUT_MS = 30000;    /* 整个环岛的最长处理时间（ms） */
    int HEX_TURN_PWM = 400;        /* 转弯时快轮的 PWM（300 → 400） */
    int white_cnt = 0;             /* 连续全白帧数（丢线判定） */
    int last_all_white = 0;        /* 上一帧是否全白，用于抑制重新压线时的 D 项冲击 */
    uint32_t last_outer_time = 0;  /* 最近一次单侧最外探头(b0/b4)压线时刻，区分直角弯漏检与直线断路 */
    int recent_outer = 0;          /* 离地全白前 180ms 内是否碰过最外探头（全白期间锁存不变） */
    /* ------连续直角弯 / 急转弯（按偏差触发，角度自适应）------ */
    int CORNER_CONFIRM = 2;        /* 触发条件连续帧数（1 → 2，防 1 帧白隙把环岛入口抢判成直角弯） */
    int CORNER_MIN_MS = 30;        /* 最少转这么久（40 → 30，高速弯道反应更快） */
    int CORNER_MAX_MS = 900;       /* 找不回中心线的最大转弯时间（1200 → 900） */
    int CORNER_PWM = 420;          /* 急转弯速度（300 → 420，匹配巡航提速） */
    int CORNER_COOL_MS = 100;      /* 转弯结束后的重新武装时间（150 → 100，适应连续急弯） */
    float TURN_ERROR_OFF = 1.2f;   /* |error| ≤ 1.2 就结束急转（线偏一格就停，剩下的交给 P/D） */
    int RECOVER_SPEED = 260;       /* 转弯后回正速度（160 → 260） */
    int RECOVER_CENTER_FRAMES = 3; /* 中心误差稳定帧数 */
    int RECOVER_MAX_MS = 280;      /* 回正最长时间（400 → 280） */
    int corner_turning = 0;
    int corner_dir = 0;
    uint32_t corner_start_time = 0;
    uint32_t corner_cool_until = 0;
    int corner_cue_cnt = 0;
    int corner_recovering = 0;
    uint32_t recover_start_time = 0;
    int recover_center_cnt = 0;

    /* ---------- 圈数、计时、蜂鸣器 ---------- */
    if (laps < 1) laps = 1;
    if (laps > 4) laps = 4;        /* lap_ms[] 只留了 4 圈 */
    int lap = 1;                   /* 现在第几圈 */
    int CROSS_PER_LAP = 5;         /* 一圈经过几次宽黑（发车线也算 1 次）：4 个十字的赛道填 5，简单椭圆填 1 */
    uint32_t run_start = 0;        /* 本次发车时刻 */
    uint32_t lap_start = 0;        /* 本圈开始时间 */
    uint32_t lap_ms[4] = {0};      /* 每圈用时，最多记 4 圈 */
    uint32_t beep_until = 0;       /* 蜂鸣器关断时刻，0 表示不在响 */
    int finished = 0;              /* 1 = 最后一圈也跑完了 */

    /* 发车：显示模式 + 蜂鸣器响一声 + 开始计时 */
    OLED_Clear();
    OLED_ShowString(0, 1, "laps");
    OLED_Number(36, 1, laps);
    OLED_ShowString(0, 3, "running...");
    OLED_Update();

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET);
    HAL_Delay(300);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);

    /* 发车时如果正压在发车线上，这一次不算一次宽黑（要跑完一圈再压到它才算） */
    Read_Sensor(sensor);
    if ((sensor[0] == 0) + (sensor[1] == 0) + (sensor[2] == 0) +
        (sensor[3] == 0) + (sensor[4] == 0) >= 3)
    {
        in_black = 1;
    }

    run_start = HAL_GetTick();
    lap_start = run_start;
    last_outer_time = run_start - 1000u;
    last_b0_time = run_start - 1000u;
    last_b4_time = run_start - 1000u;
    cross_cool_until = in_black ? (run_start + 500u) : run_start;

    while (1)
    {
        Read_Sensor(sensor);

        int black_num = (sensor[0] == 0) + (sensor[1] == 0) + (sensor[2] == 0) + (sensor[3] == 0) + (sensor[4] == 0);
        int all_white = (black_num == 0);
        int line_reacquired = (last_all_white && !all_white && white_cnt >= 5);
        last_all_white = all_white;
        int wide_black = (black_num >= 4);
        uint32_t now = HAL_GetTick();

        /* 蜂鸣器到时关掉（过圈提示音，不阻塞控制周期） */
        if (beep_until != 0 && (int32_t)(now - beep_until) >= 0)
        {
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);
            beep_until = 0;
        }

        /* 按键4 = 急停（调试/保护用；正常跑不用按） */
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
        {
            Stop();
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_RESET);
            return;
        }

        /* ================= 六边形环岛（简单版） =================
         *   入口（右转环岛）：b2+b4(外侧) -> b2+b3(内侧) -> 延时到切点
         *   顶点：中心离线，右侧 b3/b4 压线；左转环岛换成 b0/b1
         *   出口（右转环岛）：b0(外侧) -> b1(内侧) -> 延时转弯
         *   入口/出口都不要求 b2 保持压线，b2 只参与普通巡线。
         */
        int b0 = (sensor[0] == 0);
        int b1 = (sensor[1] == 0);
        int b2 = (sensor[2] == 0);
        int b3 = (sensor[3] == 0);
        int b4 = (sensor[4] == 0);

        hex_hold = 0;
        hex_ignore_side = 0;

        /* ---------- 状态 0：正常巡线，等入口 ---------- */
        if (hex_state == 0)
        {
            /* 右侧外侧脉冲 = 右转环岛（允许主线略偏到 b1）；左侧镜像 */
            int rightOuter = ((b2 || b1) && b4 && !b3 && !b0);
            int leftOuter  = ((b2 || b3) && b0 && !b1 && !b4);
            if (rightOuter || leftOuter)
            {
                hex_state = 1;
                hex_dir = rightOuter ? 1 : -1;
                hex_step = 1;
                hex_arm_time = now;
                hex_enter_time = now;
            }
        }
        /* ---------- 状态 1：已看到入口，忽略环岛侧探头沿主线稳走到切点 ---------- */
        else if (hex_state == 1)
        {
            /* 只屏蔽环岛那一侧的两路探头（右环忽略 s3/s4），保留主线侧 P/D 防止盲走跑偏 */
            hex_ignore_side = (hex_dir > 0) ? 1 : -1;
            corner_turning = 0;

            if (all_white && white_cnt >= 9)
            {
                /* 连续全白 90ms（5 路全看不到线）：说明前方已无主线（直角弯误触冲出去了），
                 * 立刻撤回并按 hex_dir 切入 Corner_Turn 救弯，绝不误进环内状态 */
                hex_state = 0;
                hex_ignore_side = 0;
                corner_turning = 1;
                corner_dir = hex_dir;
                corner_start_time = now;
                corner_recovering = 0;
                corner_cue_cnt = 0;
                white_cnt = 0;
                last_error = 0.0f;
                derivative = 0.0f;
            }
            else if (hex_step == 1)
            {
                uint32_t dt = (uint32_t)(now - hex_arm_time);
                if (wide_black && b0 && b4)
                {
                    /* 真正 4~5 路十字/发车线才撤回（不再把 b0+b4 双线或切点宽黑误杀） */
                    hex_state = 0;
                    hex_ignore_side = 0;
                }
                else if (dt > (uint32_t)HEX_ENTRY_INNER_TIMEOUT_MS)
                {
                    hex_state = 0;
                    hex_ignore_side = 0;
                }
                else
                {
                    int inner = (hex_dir > 0) ? b3 : b1;
                    if (inner)
                    {
                        hex_step = 2;
                        hex_arm_time = now;
                        hex_inner_time = now;
                    }
                }
            }
            else if (hex_step == 2)
            {
                /* 已确认入口并正在通过切点 V0：绝不被切点宽黑撤回 */
                if ((uint32_t)(now - hex_inner_time) >= (uint32_t)HEX_ENTRY_HOLD_MS)
                {
                    hex_state = 2;
                    hex_turn_start = now;
                }
            }
        }
        /* ---------- 状态 2：入口转弯 30 度 ---------- */
        else if (hex_state == 2)
        {
            if ((uint32_t)(now - hex_turn_start) >= (uint32_t)HEX_ENTRY_MS)
            {
                hex_state = 3;
                hex_loop_start = now;
                hex_lock_until = now + HEX_LOCK_MS;
                hex_cue = 0;
                hex_exit_step = 0;
                hex_reset_pd = 1;
            }
        }
        /* ---------- 状态 3：环内（循线本身交给 LINE_FOLLOW），优先找出口，再判顶点 ---------- */
        else if (hex_state == 3)
        {
            /* 进环后 HEX_BLIND_MS 内忽略主线那一侧的探头（右环岛忽略左边 s0/s1） */
            if ((uint32_t)(now - hex_loop_start) < (uint32_t)HEX_BLIND_MS)
                hex_ignore_side = (hex_dir > 0) ? -1 : 1;

            /* 出口（不依赖顶点计数）：进环满 HEX_EXIT_MIN_MS 后，识别“主线汇入 + 环边”双线特征 */
            if ((uint32_t)(now - hex_loop_start) >= (uint32_t)HEX_EXIT_MIN_MS)
            {
                int exitOuter, exitInner;
                if (hex_dir > 0)          /* 右环岛：主线在左侧汇入，环边在 b2/b3，中间至少隔 1 路白 */
                {
                    exitOuter = b0 && !b4 && ((!b1 && (b2 || b3)) || (b1 && !b2 && b3));
                    exitInner = b1 && !b4;
                }
                else                      /* 左环岛：主线在右侧汇入 */
                {
                    exitOuter = b4 && !b0 && ((!b3 && (b2 || b1)) || (b3 && !b2 && b1));
                    exitInner = b3 && !b0;
                }

                if (hex_exit_step == 0)
                {
                    if (exitOuter) hex_exit_cue++;
                    else           hex_exit_cue = 0;

                    if (hex_exit_cue >= HEX_EXIT_CONFIRM)
                    {
                        hex_exit_step = 1;
                        hex_exit_time = now;
                        hex_exit_cue = 0;
                        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET);   /* 锁定出口提示音 */
                        beep_until = now + 100;
                    }
                }
                else if (hex_exit_step == 1)
                {
                    if (exitInner) hex_exit_cue++;
                    else           hex_exit_cue = 0;

                    if (hex_exit_cue >= HEX_EXIT_CONFIRM)
                    {
                        hex_exit_step = 2;
                        hex_exit_time = now;
                        hex_exit_cue = 0;
                    }
                    else if ((uint32_t)(now - hex_exit_time) >= (uint32_t)HEX_EXIT_OUTER_MS)
                    {
                        /* 只看到外侧、内侧被两探头之间的空隙漏掉时，按时间补触发 */
                        hex_exit_step = 2;
                        hex_exit_time = now;
                        hex_exit_cue = 0;
                    }
                }
                else if (hex_exit_step == 2 &&
                         (uint32_t)(now - hex_exit_time) >= (uint32_t)HEX_EXIT_HOLD_MS)
                {
                    hex_state = 5;            /* 延时到切点，直接出口转弯 */
                    hex_turn_start = now;
                    hex_exit_step = 0;
                    hex_exit_cue = 0;
                }

                /* 锁定出口后立刻强制直行，防止 P/D 被主线向反方向拽歪 */
                if (hex_exit_step >= 1)
                {
                    hex_hold = 1;
                }
            }

            /* 顶点：未锁定出口时，只数转弯侧最外探头（右环=s4，左环=s0），单帧触发转 60 度 */
            if (hex_state == 3 && hex_exit_step == 0 && (uint32_t)now >= hex_lock_until)
            {
                int sideBlack = (hex_dir > 0) ? b4 : b0;

                if (sideBlack) hex_cue++;
                else           hex_cue = 0;

                if (hex_cue >= 1)                 /* 单帧触发，开始转 60 度 */
                {
                    hex_state = 4;
                    hex_turn_start = now;
                }
            }
            else
            {
                hex_cue = 0;
            }
        }
        /* ---------- 状态 4：顶点转弯 60 度（固定时间，不要求中心压线） ---------- */
        else if (hex_state == 4)
        {
            if ((uint32_t)(now - hex_turn_start) >= (uint32_t)HEX_VERTEX_MS)
            {
                hex_state = 3;
                hex_lock_until = now + (uint32_t)HEX_LOCK_MS;
                hex_cue = 0;
                hex_exit_step = 0;
                hex_reset_pd = 1;
            }
        }
        /* ---------- 状态 5：出口转弯 30 度 ---------- */
        else if (hex_state == 5)
        {
            if ((uint32_t)(now - hex_turn_start) >= (uint32_t)HEX_EXIT_MS)
            {
                hex_state = 6;
                hex_straight_start = now;
                hex_reset_pd = 1;
            }
        }
        /* ---------- 状态 6：出环后强制直行一段 ----------
         * 切点左右两边是镜像的：出环往东走，过切点后还会先看到 s2+s3、再看到 s2+s4，
         * 这和“入口外侧脉冲”长得一样，不直行一段时间就会被当成新环岛重新进去。
         */
        else if (hex_state == 6)
        {
            hex_hold = 1;
            if ((uint32_t)(now - hex_straight_start) >= (uint32_t)HEX_STRAIGHT_MS)
            {
                hex_state = 7;
                hex_cool_start = now;
            }
        }
        /* ---------- 状态 7：冷却，过一会再允许识别下一个环岛 ---------- */
        else if (hex_state == 7)
        {
            if ((uint32_t)(now - hex_cool_start) >= (uint32_t)HEX_COOL_MS)
            {
                hex_state = 0;
            }
        }

        /* 保护：只有明显卡死才退出；不能用 15 秒，正常跑完 A/B 环岛就可能超过 */
        if (hex_state >= 1 && hex_state <= 5 &&
            (uint32_t)(now - hex_enter_time) > (uint32_t)HEX_TIMEOUT_MS)
        {
            hex_state = 7;             /* 回到正常巡线，不要强制直行冲出赛道 */
            hex_cool_start = now;
            hex_exit_step = 0;
            hex_exit_cue = 0;
            hex_reset_pd = 1;
        }

        /* 环岛状态指示灯：亮 LED1(PB5)=识别到入口直行等切点(态1)，切到亮 LED2(PB4)=开始转弯/环内(态2~5) */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, (hex_state == 1) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, (hex_state >= 2 && hex_state <= 5) ? GPIO_PIN_SET : GPIO_PIN_RESET);

        /* 仅在压线期间更新单侧最外探头记录（排除十字 b0&&b4），进入全白后锁存不中途翻转 */
        if (!all_white)
        {
            if ((b0 ^ b4) && !wide_black)
            {
                last_outer_time = now;
            }
            recent_outer = ((uint32_t)(now - last_outer_time) < 180u);
        }

        /* 断路判定：进全白前 250ms 未碰最外探头且在 s1/s2/s3（|error|<1.1）才按直线断路给 650ms；
         * 只要进全白前 250ms 内碰过 b0/b4（直角弯/急弯漏检）或已偏到最外，150ms 立刻进丢线救弯。 */
        int centered_gap = (!recent_outer && last_valid_error > -0.75f && last_valid_error < 0.75f);
        int straight_gap = (!recent_outer && last_valid_error > -1.1f && last_valid_error < 1.1f);
        if (all_white)
        {
            if (white_cnt < 100) white_cnt++;
            if (white_cnt > 4 && straight_gap)
                error = 0.0f;
            else
                error = (last_valid_error > -0.4f && last_valid_error < 0.4f) ? 0.0f : last_valid_error;
            derivative = 0.0f;
        }
        else
        {
            white_cnt = 0;
            error = Calculate_Error_Side(sensor, hex_ignore_side) / 100.0f;
            last_valid_error = error;
        }

        /* 微分d算法：全白期间和刚重新压线的第一帧不计算 D，
         * 避免 error 从 0 跳到 ±0.5 时 Kd 产生一次明显的转向冲击。 */
        if (!all_white && !line_reacquired)
        {
            derivative = (error < 3.0f) ? (D_FILTER * derivative + (1.0f - D_FILTER) * (error - last_error)) : 0.0f;
            if (derivative >  D_CLAMP) derivative =  D_CLAMP;
            if (derivative < -D_CLAMP) derivative = -D_CLAMP;
        }
        else
        {
            derivative = 0.0f;
        }

        /* 转弯刚结束：把 P/D 状态清零，避免微分项抖动 */
        if (hex_reset_pd)
        {
            error = 0.0f;
            derivative = 0.0f;
            last_error = 0.0f;
            last_valid_error = 0.0f;
            hex_reset_pd = 0;
        }

        /* 等切点：强制直行 */
        if (hex_hold)
        {
            error = 0.0f;
            derivative = 0.0f;
            last_error = 0.0f;
            corner_turning = 0;      /* 强制直行期间不允许直角弯逻辑接管 */
        }

        /*---------- 急转弯识别（直角弯 / 120° 缓弯统一处理） ----------
         * 右转：b4 外侧压线，b0/b1 对侧不压线；中心 b2 压线时要求 b3 也压线。
         * 这样允许 b2+b3+b4，同时排除六边形入口的 b2+b4 图案。
         * 左转做镜像判断。 */
        int right_edge = b4 && !b0 && !b1 && (b3 || !b2);
        int left_edge  = b0 && !b3 && !b4 && (b1 || !b2);
        int turn_cue = right_edge ? 1 : (left_edge ? -1 : 0);

        if (hex_state == 0 && !corner_turning && !wide_black &&
            now >= corner_cool_until && turn_cue != 0)
        {
            corner_cue_cnt++;
            if (corner_cue_cnt >= CORNER_CONFIRM)
            {
                corner_turning = 1;
                corner_dir = turn_cue;
                corner_start_time = now;
                corner_recovering = 0;
                corner_cue_cnt = 0;
                white_cnt = 0;
                last_error = 0.0f;     /* 清 P/D，防止刚进转弯时 D 项跳一下 */
                derivative = 0.0f;
            }
        }
        else
        {
            corner_cue_cnt = 0;
        }




        /* 过十字/发车线计次：必须 60ms 内左右最外探头 b0 与 b4 都压过黑且当前 >=3 路黑
         * （既允许略斜压十字不同帧触发，又彻底排除单侧直角弯 b0..b3 / b1..b4 误计），
         * 仅在非环岛且非急转弯期间计次，加 600ms 冷却防重计，计次短响 60ms */
        if (b0) last_b0_time = now;
        if (b4) last_b4_time = now;
        int cross_both_sides = ((uint32_t)(now - last_b0_time) <= 50u &&
                                (uint32_t)(now - last_b4_time) <= 50u);
        if (hex_state == 0 && !corner_turning && black_num >= 3 && cross_both_sides &&
            (int32_t)(now - cross_cool_until) >= 0)
        {
            if (!in_black)
            {
                in_black = 1;
                num_cross++;
                cross_cool_until = now + 450u;
                HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET);
                beep_until = now + 60u;
            }
        }
        else if (black_num < 3)
        {
            in_black = 0;
        }

        /* ---------- 计圈：每圈经过 CROSS_PER_LAP 次宽黑 ---------- */
        if (num_cross >= CROSS_PER_LAP * lap)
        {
            lap_ms[lap] = now - lap_start;
            if (lap < laps)
            {
                lap++;                                   /* 这一圈跑完，不停车，继续下一圈 */
                lap_start = now;
                HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET);   /* 过圈响一声 */
                beep_until = now + 120;
            }
            else
            {
                finished = 1;
            }
        }

        /* 状态选择 */
        State prev_state = state;
        if (finished)                 /* 最后一圈到达发车点 */
        {
            state = FINISH;
        }
        else if (hex_state == 2 || hex_state == 4 || hex_state == 5)
        {
            state = Hexagon_Turn;
        }
        else if (hex_state == 1 || hex_state == 3 || hex_state == 6)
        {
            state = LINE_FOLLOW;     /* 等切点/环内/出环回正阶段强制循线，不掉入丢线 */
        }
        else if (corner_turning)
        {
            state = Corner_Turn;
        }
        else if (all_white && straight_gap && white_cnt < GAP_HOLD)    /* 断路 */
        {
            state = LINE_FOLLOW;
        }
        else if (white_cnt >= WHITE_HOLD)
        {
            state = LOST_LINE;
        }
        else if (wide_black)
        {
            state = LINE_FOLLOW;
        }
        else
        {
            state = LINE_FOLLOW;
        }

        /* 从丢线状态重新找到线后，先低速回正 */
        if (prev_state == LOST_LINE && state == LINE_FOLLOW && !all_white && !corner_recovering)
        {
            corner_recovering = 1;
            recover_start_time = now;
            recover_center_cnt = 0;
        }

        /* 丢线方向记忆 */
        last_error = error;
        if (!all_white)
        {
            int bl = b0 + b1;       /* 左边几路压线 */
            int br = b3 + b4;       /* 右边几路压线 */
            if (!(b0 && b4))        /* 两侧最外同时压线（十字）时不更新 */
            {
                if (br > bl)
                {
                    last_dir = 1;
                    last_dir_center_frames = 0;
                }
                else if (bl > br)
                {
                    last_dir = -1;
                    last_dir_center_frames = 0;
                }
                else
                {
                    /* 只有中心压线时先保留上一次左右方向，防止
                     * b3+b4 -> b2 -> 全白 时把方向清成 0。 */
                    if (last_dir_center_frames < 1000) last_dir_center_frames++;
                    if (last_dir_center_frames >= LAST_DIR_CLEAR_FRAMES) last_dir = 0;
                }
            }
        }

        LeftMotor_Forward();
        RightMotor_Forward();



        switch (state)
        {
        case LINE_FOLLOW:                  /* 直线 */
        steer = (int)(Kp * error) + (int)(Kd * derivative);
        int follow_speed = BASE_SPEED;
        if (hex_state == 6) follow_speed = HEX_EXIT_SPEED;
        if (all_white && hex_state == 0)
            follow_speed = straight_gap ? GAP_SPEED : HOLD_SPEED;
        if (corner_recovering)
        {
            if (!all_white && error > -0.6f && error < 0.6f) recover_center_cnt++;
            else recover_center_cnt = 0;
            if (recover_center_cnt >= RECOVER_CENTER_FRAMES ||
                (int32_t)(now - recover_start_time) >= RECOVER_MAX_MS)
                corner_recovering = 0;
            follow_speed = RECOVER_SPEED;
        }
        Set_Motor(follow_speed - MOTOR_BIAS + steer,
                  follow_speed + MOTOR_BIAS - steer, DEAD_PWM);
        break;
        case LOST_LINE:                    /* 丢线：朝最后偏差方向转 */
        if (centered_gap && white_cnt < 15)   /* 刚丢线时先按断路直行，超过 ~150ms 还没线就按方向找线 */
            Set_Motor(GAP_SPEED - MOTOR_BIAS,
                      GAP_SPEED + MOTOR_BIAS, DEAD_PWM);
        else if (last_dir < 0)     Set_Motor(0, LOST_TURN_PWM, DEAD_PWM);
        else if (last_dir > 0)     Set_Motor(LOST_TURN_PWM, 0, DEAD_PWM);
        else                       Set_Motor(HOLD_SPEED - MOTOR_BIAS,
                                             HOLD_SPEED + MOTOR_BIAS, DEAD_PWM);
        break;
        case Corner_Turn:
        {
            uint32_t corner_ms = (uint32_t)(now - corner_start_time);
            /* 线回到中心附近就算转到位：90° 会转到 ~90°，120° 只转到 ~60° 自动停（全白不算回中） */
            int line_centered = (!all_white && error > -TURN_ERROR_OFF && error < TURN_ERROR_OFF);

            /* 转够最短时间且线已回中心，或者到了最长转时限 -> 结束 */
            if (corner_ms >= (uint32_t)CORNER_MAX_MS ||
                (corner_ms >= (uint32_t)CORNER_MIN_MS && line_centered))
            {
                corner_turning = 0;
                corner_cool_until = now + CORNER_COOL_MS;
                corner_recovering = 1;
                recover_start_time = now;
                recover_center_cnt = 0;
                white_cnt = 0;
                error = 0.0f;
                last_error = 0.0f;
                derivative = 0.0f;
                Set_Motor(RECOVER_SPEED - MOTOR_BIAS, RECOVER_SPEED + MOTOR_BIAS, DEAD_PWM);
            }
            else
            {
                if (corner_dir > 0) Set_Motor(CORNER_PWM, 0, DEAD_PWM);
                else                Set_Motor(0, CORNER_PWM, DEAD_PWM);
            }
            break;
        }
        case Hexagon_Turn:                 /* 六边形环岛：固定差速转弯 */
            if (hex_dir > 0) Set_Motor(HEX_TURN_PWM, 0, DEAD_PWM);
            else             Set_Motor(0, HEX_TURN_PWM, DEAD_PWM);
            break;
        case FINISH:
        Stop();
        break;
        }

        if (finished) break;               /* 最后一圈跑完，去显示成绩 */

        HAL_Delay(10);
    }

    /* ---------- 停车、显示成绩 ---------- */
    Stop();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET);
    HAL_Delay(200);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);

    OLED_Clear();
    OLED_ShowString(0, 0, "Lap time");
    for (int i = 1; i <= laps && i <= 4; i++)
    {
        OLED_ShowString(0, (uint8_t)(i * 2), "L");
        OLED_Number(6, (uint8_t)(i * 2), i);
        OLED_Number(18, (uint8_t)(i * 2), (int32_t)lap_ms[i]);
        OLED_ShowString(60, (uint8_t)(i * 2), "ms");
    }
    if (laps > 1)
    {
        OLED_ShowString(0, 6, "Total");
        OLED_Number(36, 6, (int32_t)(lap_ms[1] + lap_ms[2]));
        OLED_ShowString(78, 6, "ms");
    }
    OLED_ShowString(0, 7, "key4: back");
    OLED_Update();

    /* 按按键4退出（成绩留在屏上给评委看） */
    while (1)
    {
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
        {
            HAL_Delay(40);
            if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
            {
                break;
            }
        }
    }
}

/* ==========================================================================
 * 参数设置与掉电保存
 *
 * 三个参数：基础速度、Kp、Kd，存在内部 Flash 的最后一页。
 * STM32F103C8T6：Flash 64KB，页大小 1KB，最后一页地址 0x0800FC00。
 * ========================================================================== */
static int32_t g_base_speed = 420;    /* 基础速度，整体提速（300 → 420，参数页可改） */
static int32_t g_kp = 220;            /* 巡线比例参数（随提速同步加强 160 → 220） */
static int32_t g_kd = 1100;           /* 巡线微分参数（随提速同步加强 800 → 1100） */

static const uint32_t PARAM_ADDR  = 0x0800FC00u;   /* Flash 最后一页首地址 */
static const uint32_t PARAM_MAGIC = 0x5A5A2032u;   /* 存过参数的标志（改这个数 = 旧存档作废，用新默认值） */

/* 上电从 Flash 读参数；没存过或者校验不对就保持默认值 */
static void Param_Load(void)
{
    uint32_t *flash = (uint32_t *)(uintptr_t)PARAM_ADDR;

    if (flash[0] != PARAM_MAGIC)
    {
        return;
    }
    if (flash[4] != (flash[0] + flash[1] + flash[2] + flash[3]))   /* 校验和 */
    {
        return;
    }
    g_base_speed = (int32_t)flash[1];
    g_kp         = (int32_t)flash[2];
    g_kd         = (int32_t)flash[3];
}

/* 保存参数：擦掉最后一页，再写 5 个字（标志、3 个参数、校验和）。
 * 成功返回 1，失败返回 0 */
static int Param_Save(void)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_error = 0;
    uint32_t buf[5];
    int i;

    buf[0] = PARAM_MAGIC;
    buf[1] = (uint32_t)g_base_speed;
    buf[2] = (uint32_t)g_kp;
    buf[3] = (uint32_t)g_kd;
    buf[4] = buf[0] + buf[1] + buf[2] + buf[3];

    HAL_FLASH_Unlock();

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = PARAM_ADDR;
    erase.NbPages = 1;
    if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return 0;
    }

    for (i = 0; i < 5; i++)
    {
        /* F1 硬件每次只写 16 位：HAL 里的 FLASH_TYPEPROGRAM_WORD 会自己拆成 2 次半字写，
         * 所以这里传 32 位数据、4 字节对齐的地址就行，一共写 20 字节 */
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, PARAM_ADDR + i * 4, buf[i]) != HAL_OK)
        {
            HAL_FLASH_Lock();
            return 0;
        }
    }

    HAL_FLASH_Lock();
    return 1;
}

/* 读按键：返回 1~4，没按返回 0；按下后等松手，避免连续加减 */
static int Key_Read(void)
{
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
    {
        HAL_Delay(30);
        if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
        {
            while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET) { }
            return 1;
        }
    }
    else if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_RESET)
    {
        HAL_Delay(30);
        if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_RESET)
        {
            while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_RESET) { }
            return 2;
        }
    }
    else if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET)
    {
        HAL_Delay(30);
        if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET)
        {
            while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET) { }
            return 3;
        }
    }
    else if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
    {
        HAL_Delay(30);
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
        {
            while (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET) { }
            return 4;
        }
    }
    return 0;
}

/* 参数设置页：
 *   按键1/2 移动光标；按键3 进入修改（修改时按键1 减、按键2 加、按键3 确定）；
 *   光标在“Save”上按按键3 = 存进 Flash 并退出；按键4 = 不保存退出 */
static void Params_Menu(void)
{
    int cursor = 0;                   /* 0=Base 1=Kp 2=Kd 3=Save */
    int editing = 0;                  /* 1 = 正在改当前参数 */
    int edit_value = 0;
    int value[3];
    int step[3] = {10, 10, 100};      /* 每次加减的步长 */
    int low[3]  = {100, 0, 0};        /* 下限 */
    int high[3] = {999, 500, 3000};   /* 上限 */
    int key;

    value[0] = (int)g_base_speed;
    value[1] = (int)g_kp;
    value[2] = (int)g_kd;

    while (Key_Read() != 0) { }   /* 等进入这一页的按键松开，免得直接进“修改” */

    while (1)
    {
        /* ---------- 显示 ---------- */
        OLED_Clear();
        OLED_ShowString(0, 0, editing ? "Edit" : "Params");
        OLED_ShowString(8, 1, "Base");
        OLED_ShowString(8, 2, "Kp");
        OLED_ShowString(8, 3, "Kd");
        OLED_ShowString(8, 4, "Save");
        OLED_Number(40, 1, (editing && cursor == 0) ? edit_value : value[0]);
        OLED_Number(40, 2, (editing && cursor == 1) ? edit_value : value[1]);
        OLED_Number(40, 3, (editing && cursor == 2) ? edit_value : value[2]);
        OLED_ShowString(0, cursor + 1, editing ? "*" : ">");
        OLED_ShowString(0, 7, editing ? "k1:low k2:high k3:ok" : "k3:set k4:back");
        OLED_Update();

        /* ---------- 按键 ---------- */
        key = Key_Read();
        if (key == 0)
        {
            continue;
        }

        if (editing)
        {
            if (key == 1)                       /* 减 */
            {
                edit_value -= step[cursor];
                if (edit_value < low[cursor]) edit_value = high[cursor];
            }
            else if (key == 2)                  /* 加 */
            {
                edit_value += step[cursor];
                if (edit_value > high[cursor]) edit_value = low[cursor];
            }
            else if (key == 3)                  /* 确定 */
            {
                value[cursor] = edit_value;
                editing = 0;
            }
            else                               /* 按键4：放弃这次修改 */
            {
                editing = 0;
            }
        }
        else
        {
            if (key == 1)                       /* 光标下移 */
            {
                cursor++;
                if (cursor > 3) cursor = 0;
            }
            else if (key == 2)                  /* 光标上移 */
            {
                cursor--;
                if (cursor < 0) cursor = 3;
            }
            else if (key == 3)
            {
                if (cursor == 3)               /* Save：写 Flash 后退出 */
                {
                    g_base_speed = value[0];
                    g_kp = value[1];
                    g_kd = value[2];
                    OLED_Clear();
                    OLED_ShowString(0, 1, Param_Save() ? "Saved" : "Save fail");
                    OLED_Update();
                    HAL_Delay(800);
                    return;
                }
                editing = 1;                   /* 进入修改 */
                edit_value = value[cursor];
            }
            else                               /* 按键4：不保存退出 */
            {
                return;
            }
        }
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  OLED_Init();
  OLED_Diagnose();
  Param_Load();     /* 从 Flash 读回上次保存的参数（赛题 6.2） */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

  int cursor = 0;  /*主菜单光标*/
  int x = 0;
  int32_t a = 0;
  int cursor1 = 0; /*循迹菜单光标*/
  GPIO_PinState last_key1 = GPIO_PIN_SET;
  GPIO_PinState last_key2 = GPIO_PIN_SET;

  back:
      last_key1 = GPIO_PIN_SET;
      last_key2 = GPIO_PIN_SET;
      a = 0;
      x = 0;           /*清掉 LED 交替闪烁状态，下次进子菜单从常灭开始*/
      cursor = 0;      /*重置光标*/
      cursor1 = 0;
	  while (1)
		{
		  GPIO_PinState key1 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9);

		  if(key1 == GPIO_PIN_RESET && last_key1 == GPIO_PIN_SET)
		  {
			  HAL_Delay(40);
			  if(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
			  {
				  cursor++;          /*按下按键1光标下移*/
				  if(cursor > 3)
				  {
					  cursor = 0;
				  }
			  }
			  last_key1 = GPIO_PIN_RESET;
		  }
		  else if(key1 == GPIO_PIN_SET)
		  {
			  last_key1 = GPIO_PIN_SET;
		  }
		  GPIO_PinState key2 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8);

		  if(key2 == GPIO_PIN_RESET && last_key2 == GPIO_PIN_SET)
		  {
			  HAL_Delay(40);
			  if(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_RESET)
			  {
				  cursor--;        /*按下按键2光标上移*/
				  if(cursor < 0)
				  {
					  cursor = 3;
				  }
			  }
					last_key2 = GPIO_PIN_RESET;
		  }
		  else if(key2 == GPIO_PIN_SET)
		  {
			  last_key2 = GPIO_PIN_SET;
		  }

		  OLED_Clear();
		  OLED_ShowString(10,1,"LED Control");
		  OLED_ShowString(10,3,"Information");
		  OLED_ShowString(10,5,"Line Follow");
		  OLED_ShowString(10,7,"Extension");

		  if(cursor == 0)
		  {
			  OLED_ShowString(0, 1, ">");
		  }
		  else if(cursor == 1)
		  {
			  OLED_ShowString(0, 3, ">");
		  }
		  else if(cursor == 2)
		  {
			  OLED_ShowString(0, 5, ">");
		  }
		  else if(cursor == 3)
		  {
			  OLED_ShowString(0, 7, ">");
		  }
		  OLED_Update();    /* 把主菜单刷到屏上（原来漏了这一句，所以上电看不到主界面） */

		  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET)    /*按下按键3进入子菜单*/
		  {
			  if (cursor == 0)   /*子菜单1：led*/
			  {
				  while(1)
				  {
					  if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)    /*按下按键4返回主菜单*/
					  {
						  HAL_Delay(40);
						  if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
						  {
							  /*赛题 2c：返回主菜单前两个 LED 要灭*/
							  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
							  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
							  goto back;
						  }

					  }
					  OLED_Clear();
					  OLED_ShowString(1,1,"mode1");
					  OLED_ShowString(1,3,"mode2");
					  OLED_ShowString(1,5,"LED1:off");
					  OLED_ShowString(1,7,"LED2:off");

					  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
					  {
						  HAL_Delay(40);
						  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
						  {
							  while (1)
							  {
								  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
								  {
									  HAL_Delay(40);
									  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
									  {
										  HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_5);    /*按下按键1两灯状态反转*/
										  HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_4);
										  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5) == GPIO_PIN_RESET)
										  {
											  OLED_Clear();
											  OLED_ShowString(1,1,"mode1");
											  OLED_ShowString(1,3,"mode2");
											  OLED_ShowString(1,5,"LED1:off");
											  OLED_ShowString(1,7,"LED2:off");
											  OLED_Update();
											  }
										  else
										  {
											  OLED_Clear();
											  OLED_ShowString(1,1,"mode1");
											  OLED_ShowString(1,3,"mode2");
											  OLED_ShowString(1,5,"LED1:on");
											  OLED_ShowString(1,7,"LED2:on");
											  OLED_Update();

											  }
										  /* 等按键1松手：一次按下只翻转一次（消抖），按住不会来回闪 */
										  while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET) { }
										  HAL_Delay(20);
									  }
								  }
								  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_RESET)     /*按下按键2，退出循环，进入两灯交替闪烁*/
								  {
									  HAL_Delay(40);
									  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_RESET)
									  {
										  x = 1;
										  break;
									  }

								  }
								  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)    /*按键4：关灯并返回主菜单*/
								  {
									  HAL_Delay(40);
									  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
									  {
									  	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
									  	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
									  	goto back;
									  }
								  }
							  }
						  }
					  }

					  if (x == 1 )
					  {

						  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5,GPIO_PIN_RESET);
						  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4,GPIO_PIN_RESET);
						  int blink_last = HAL_GetTick();
						  int blinking = 0;
						  while(1)
						  {
							  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
							  {
								  HAL_Delay(20);
								  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
								  {
									  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5,GPIO_PIN_RESET);
									  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4,GPIO_PIN_RESET);
									  goto back;
								  }
							  }
							  if (HAL_GetTick()-blink_last >= 1000)     /*通过gettick（）实现交替闪烁*/
							  {
								  blink_last = HAL_GetTick();
								  blinking = !blinking;
								  if (blinking)
								  {
									  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);
									  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
									  OLED_Clear();
									  OLED_ShowString(1,1,"mode1");
									  OLED_ShowString(1,3,"mode2");
									  OLED_ShowString(1,5,"LED1:on");
									  OLED_ShowString(1,7,"LED2:off");
									  OLED_Update();
								  }
								  else
								  {
									  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
									  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);
									  OLED_Clear();
									  OLED_ShowString(1,1,"mode1");
									  OLED_ShowString(1,3,"mode2");
									  OLED_ShowString(1,5,"LED1:off");
									  OLED_ShowString(1,7,"LED2:on");
									  OLED_Update();
								  }
							  }
						  }
					  }
					  OLED_Update();

				  }



			  }
			  else if (cursor == 1)      /*子菜单2：uart数据通信*/
			  {
				  while (1)
				  {

					  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
					  {
						  HAL_Delay(40);
						  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
						  {
							  goto back;
						  }
					  }

					  OLED_Clear();
					  OLED_ShowString(1,1,"xiangfangyu");
					  OLED_ShowString(1,3,"32602377");
					  OLED_ShowString(1,5,"a = ");
					  OLED_Number(25,5,a);
					  OLED_Update();
					  uint8_t  data;
					  int fu = 0;    /*正负号判断：收到 '-' 就置 1*/
					  int sum = 0;   /*始终按正数累加，最后再取负*/
					  char order[20] = {0};    /*存储get a命令*/
					  int i = 0;
					  while(HAL_UART_Receive(&huart1,&data,1,200)==HAL_OK)   /*200ms内没接收到数据则判断为发送结束*/
					  {

							  if (data>='0' && data<='9' )    /*输入的是数字*/
							  {
								  sum = sum*10 + (data - '0');     /*字符转换为整形（不要在这里变号）*/
								  a = (fu == 1) ? -sum : sum;      /*有 '-' 就是负数*/
							  }
							  else if (data == '-')
							  {
								  fu = 1;
							  }
							  else     /*输入的是命令*/
							  {
								  if (i < 19)        /*防数组越界*/
								  {
									  order[i] = data;
									  i++;
								  }
							  }
					  }
					  while (1)
					  {
						  order[5] = '\0';

						  if (strcmp((char *)order,"GET A") == 0)  /*若命令为get a*/
						  {
							  sprintf(order,"%ld\r\n",a);   /*把a转换为字符串放入数组order中*/
							  HAL_UART_Transmit(&huart1,(uint8_t *)order,strlen(order),HAL_MAX_DELAY);
							  break;
						  }
						  if (order[0] == 0)
						  {
							  break;
						  }
						  break;    /*不认识的命令直接丢掉，别卡在这个循环里*/
					  }



			  }

			  }
			  else if (cursor == 2)   /*子菜单3：循迹*/
			  {
				  GPIO_PinState last_lf_key1 = GPIO_PIN_SET;
				  GPIO_PinState last_lf_key2 = GPIO_PIN_SET;

				  while (1)
				  {
					  /* 按键4返回主菜单 */
					  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
					  {
						  HAL_Delay(40);
						  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
						  {
							  goto back;
						  }
					  }

					  /* 按键1、2移动光标 */
					  GPIO_PinState lf_key1 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9);
					  if (lf_key1 == GPIO_PIN_RESET && last_lf_key1 == GPIO_PIN_SET)
					  {
						  HAL_Delay(40);
						  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
						  {
							  cursor1++;
							  if (cursor1 > 2)
							  {
								  cursor1 = 0;
							  }
						  }
						  last_lf_key1 = GPIO_PIN_RESET;
					  }
					  else if (lf_key1 == GPIO_PIN_SET)
					  {
						  last_lf_key1 = GPIO_PIN_SET;
					  }

					  GPIO_PinState lf_key2 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8);
					  if (lf_key2 == GPIO_PIN_RESET && last_lf_key2 == GPIO_PIN_SET)
					  {
						  HAL_Delay(40);
						  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_RESET)
						  {
							  cursor1--;
							  if (cursor1 < 0)
							  {
								  cursor1 = 2;
							  }
						  }
						  last_lf_key2 = GPIO_PIN_RESET;
					  }
					  else if (lf_key2 == GPIO_PIN_SET)
					  {
						  last_lf_key2 = GPIO_PIN_SET;
					  }

					  OLED_Clear();
					  OLED_ShowString(10, 1, "Sensor");
					  OLED_ShowString(10, 3, "Run 1 lap");
					  OLED_ShowString(10, 5, "Run 2 laps");

					  if (cursor1 == 0)
					  {
						  OLED_ShowString(0, 1, ">");
					  }
					  else if (cursor1 == 1)
					  {
						  OLED_ShowString(0, 3, ">");
					  }
					  else
					  {
						  OLED_ShowString(0, 5, ">");
					  }

					  OLED_Update();

					  /* 按键3进入选中的功能 */
					  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET)
					  {
						  HAL_Delay(100);
						  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET)
						  {
							  if (cursor1 == 0)
							  {
								  Sensor_Show();      /* 传感器状态，按键4返回 */
							  }
							  else if (cursor1 == 1)
							  {
								  Line_Follow_Run(1, g_base_speed, g_kp, g_kd); /* 跑一圈，按键4返回 */
							  }
							  else
							  {
								  Line_Follow_Run(2, g_base_speed, g_kp, g_kd); /* 跑两圈，按键4返回 */
							  }
						  }
					  }
				  }
			  }
			  else if (cursor == 3)   /*子菜单4：拓展功能*/
			  {
				  while (1)
				  {
					  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)    /*按键4返回主菜单*/
					  {
						  HAL_Delay(40);
						  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
						  {
							  goto back;
						  }
					  }

					  OLED_Clear();
					  OLED_ShowString(0, 1, "Extension");
					  OLED_ShowString(10, 3, "Params");
					  OLED_ShowString(0, 3, ">");
					  OLED_ShowString(0, 7, "k3:enter k4:back");
					  OLED_Update();

					  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET)    /*按键3进入参数设置*/
					  {
						  HAL_Delay(40);
						  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET)
						  {
							  Params_Menu();
						  }
					  }
				  }
			  }

	}


    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
}
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 7;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pins : PA0 PA1 PA2 PA3
                           PA4 PA8 PA9 PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3
                          |GPIO_PIN_4|GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PA11 */
  GPIO_InitStruct.Pin = GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB4 PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* 电机方向脚：左电机 PB0/PB1，右电机 PB10/PB11（原工程没有初始化，巡线要用） */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_10|GPIO_PIN_11, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_10|GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
