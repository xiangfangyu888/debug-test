/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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

/* ==========================================================================
 * 巡线功能（算法来自 car 工程，控制参数和判据没有改）
 *
 * 和 car 工程相比只有三处“工程/接线”上的差异：
 *   1. PWM 用 OLED 工程的 TIM2：CH1(PA15) 左轮、CH2(PB3) 右轮；
 *   2. 电机方向脚 PB0/PB1/PB10/PB11 原来没有初始化，已在 MX_GPIO_Init() 里补上；
 *   3. 按赛题基础部分加了发车/过圈蜂鸣、自动计时和每圈用时显示。
 *
 * 2026-11-01 同步 car 工程新版：六边形环岛入口/出口改成“定时确认”，
 * 参数同步为 Kd=1100、BASE/HOLD/GAP=320/160/320、RECOVER=160 等。
 * ========================================================================== */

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

/* 循迹跑 laps 圈：跑完显示每圈用时，按键4返回 */
static void Line_Follow_Run(int laps)
{
    /* ---------- 控制参数（car 工程原值） ---------- */
    int sensor[5] = {0};
    float error = 0, last_error = 0, last_valid_error = 0;
    float derivative = 0;
    int Kp = 100, Kd = 1100;
    float D_FILTER = 0.5f;         /* 微分级低通 */
    float D_CLAMP  = 0.2f;         /* 微分限幅(Kd*D 最大 ±300) */
    int steer = 0;
    int MOTOR_BIAS = 0;           /* 右电机补偿 */
    int DEAD_PWM = 200;            /* 电机死区 */
    int BASE_SPEED = 320;
    int HOLD_SPEED = 160;          /* 短暂全白时的保持速度 */
    int GAP_SPEED = 320;           /* 直线断路时的保持速度 */
    int WHITE_HOLD = 30;           /* 连续全白帧数：约 300ms */
    int GAP_HOLD = 80;             /* 直线断路保持帧数：约 800ms */
    int LOST_TURN_PWM = 400;       /* 真正丢线后的持续找线速度 */
    State state = LINE_FOLLOW;
    int last_dir = 0;       /* -1 左 / +1 右 / 0 居中 */
    uint8_t num_cross = 0;
    uint8_t in_black = 0;
    /* ------六边形环岛（简单版）------ */
    int hex_state = 0;             /* 0正常 1等切点 2入口转弯 3环内 4顶点转弯 5出口转弯 6出环回正 7冷却 */
    int hex_dir = 1;               /* +1 岛在右（右转环岛） / -1 岛在左（左转环岛） */
    int hex_step = 0;              /* 入口：1 已见外侧脉冲 2 已见内侧脉冲 */
    int hex_vertex = 0;            /* 已经过的顶点数 */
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
    int HEX_ENTRY_MS = 130;        /* 入口右转 30 度的时间（ms）；偏大就继续调小 */
    int HEX_ENTRY_HOLD_MS = 300;   /* 内侧信号后再直行多久才开始入口转弯（ms） */
    int HEX_ENTRY_TIMEOUT_MS = 600;/* 等入口信号的最长时间（ms） */
    int HEX_VERTEX_MS = 380;       /* 顶点右转 60 度的时间（ms，上限） */
    int HEX_EXIT_MS = 190;         /* 出口右转 30 度的时间（ms） */
    int HEX_EXIT_HOLD_MS = 180;    /* 出口内侧信号后再直行多久（ms） */
    int HEX_EXIT_OUTER_MS = 220;   /* 只看到出口外侧信号时的等待上限（ms） */
    int HEX_EXIT_CONFIRM = 2;      /* 出口外侧/内侧连续确认帧数 */
    int HEX_STRAIGHT_MS = 1000;    /* 出环后强制直行时间（ms），期间不识别新环岛 */
    int HEX_EXIT_SPEED = 320;      /* 出环强制直行速度 */
    int HEX_COOL_MS = 800;         /* 回正之后，再冷却多久才允许识别环岛（ms） */
    int HEX_LOCK_MS = 500;         /* 转弯后多久内不判顶点（ms） */
    int HEX_BLIND_MS = 900;        /* 进环后忽略主线侧探头的时间（ms） */
    int HEX_TIMEOUT_MS = 30000;    /* 整个环岛的最长处理时间（ms） */
    int HEX_TURN_PWM = 300;        /* 转弯时快轮的 PWM */
    int white_cnt = 0;             /* 连续全白帧数（丢线判定） */
    /* ------连续直角弯------ */
    int CORNER_CONFIRM = 2;        /* 外侧探头连续压线帧数 */
    int CORNER_MIN_MS = 100;       /* 至少转这么久 */
    int CORNER_MAX_MS = 700;       /* 找不回中心线的最大转弯时间 */
    int CORNER_PWM = 300;          /* 直角弯转弯速度 */
    int CORNER_COOL_MS = 150;      /* 转弯结束后的重新武装时间 */
    int RECOVER_SPEED = 160;       /* 转弯后回正速度 */
    int RECOVER_CENTER_FRAMES = 3; /* 中心误差稳定帧数 */
    int RECOVER_MAX_MS = 400;      /* 回正最长时间 */
    int corner_turning = 0;
    int corner_dir = 0;
    uint32_t corner_start_time = 0;
    uint32_t corner_cool_until = 0;
    int corner_cue_cnt = 0;
    int corner_recovering = 0;
    uint32_t recover_start_time = 0;
    int recover_center_cnt = 0;

    /* ---------- 圈数、计时、蜂鸣器（新增，对应基础部分 4b/4c） ---------- */
    if (laps < 1) laps = 1;
    if (laps > 4) laps = 4;        /* lap_ms[] 只留了 4 圈 */
    int lap = 1;                   /* 现在第几圈 */
    int CROSS_PER_LAP = 5;         /* 一圈经过几次宽黑（发车线也算 1 次）：4 个十字的赛道填 5，简单椭圆填 1 */
    uint32_t run_start = 0;        /* 本次发车时间，用来做超时保护 */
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

    while (1)
    {
        Read_Sensor(sensor);

        int black_num = (sensor[0] == 0) + (sensor[1] == 0) + (sensor[2] == 0) + (sensor[3] == 0) + (sensor[4] == 0);
        int all_white = (black_num == 0);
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
            return;
        }

        /* 安全兜底：整次运行超过 2 分钟还没跑完就停车（正常一圈 40~60s） */
        if ((uint32_t)(now - run_start) > 120000)
        {
            lap_ms[lap] = now - lap_start;
            Stop();
            break;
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
            /* 右侧外侧脉冲 = 右转环岛（岛在右）；左侧外侧脉冲 = 左转环岛（岛在左） */
            int rightOuter = (b2 && b4 && !b3 && !b0 && !b1);
            int leftOuter  = (b2 && b0 && !b1 && !b3 && !b4);
            if (rightOuter || leftOuter)
            {
                hex_state = 1;
                hex_dir = rightOuter ? 1 : -1;
                hex_step = 1;
                hex_arm_time = now;
                hex_enter_time = now;
            }
        }
        /* ---------- 状态 1：已看到入口，保持直行等切点 ---------- */
        else if (hex_state == 1)
        {
            hex_hold = 1;
            if ((uint32_t)(now - hex_arm_time) > (uint32_t)HEX_ENTRY_TIMEOUT_MS)
            {
                hex_state = 0;
            }
            else if (hex_step == 1)
            {
                /* 内侧只认转弯侧的 b3（右环岛）或 b1（左环岛），不要求 b2 压线 */
                int inner = (hex_dir > 0) ? (b3 && !b0 && !b1)
                                         : (b1 && !b0 && !b3 && !b4);
                if (inner)
                {
                    hex_step = 2;
                    hex_arm_time = now;
                    hex_inner_time = now;
                }
            }
            else if (hex_step == 2 &&
                     (uint32_t)(now - hex_inner_time) >= (uint32_t)HEX_ENTRY_HOLD_MS)
            {
                /* 固定延时到切点，不让中心探头提前触发转弯 */
                hex_state = 2;
                hex_turn_start = now;
                hex_vertex = 0;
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
        /* ---------- 状态 3：环内（循线本身交给 LINE_FOLLOW），这里只找顶点 / 出口 ---------- */
        else if (hex_state == 3)
        {
            /* 进环后 900ms 内忽略主线那一侧的探头（右环岛忽略左边 s0/s1） */
            if ((uint32_t)(now - hex_loop_start) < (uint32_t)HEX_BLIND_MS)
                hex_ignore_side = (hex_dir > 0) ? -1 : 1;

            /* 顶点：只数转弯侧最外探头（右环=s4，左环=s0），连续 2 帧确认。
             * 不再要求另一侧无黑，避免车身偏一点就漏掉整个顶点计数。 */
            if (hex_vertex < 5 && (uint32_t)now >= hex_lock_until)
            {
                int sideBlack = (hex_dir > 0) ? b4 : b0;

                if (sideBlack) hex_cue++;
                else           hex_cue = 0;

                if (hex_cue >= 2)                 /* 连续 2 帧，开始转 60 度 */
                {
                    hex_state = 4;
                    hex_turn_start = now;
                    hex_vertex++;
                }
            }
            else
            {
                hex_cue = 0;
            }

            /* 出口：经过5个顶点后，只看主线汇入侧，不要求中心压线 */
            if (hex_vertex >= 5 && (uint32_t)now >= hex_lock_until)
            {
                int exitOuter, exitInner;
                if (hex_dir > 0)          /* 右环岛：主线在左侧汇入 */
                {
                    exitOuter = b0 && !b3 && !b4;
                    exitInner = b1 && !b3 && !b4;
                }
                else                      /* 左环岛：主线在右侧汇入 */
                {
                    exitOuter = b4 && !b0 && !b1;
                    exitInner = b3 && !b0 && !b1;
                }

                if (hex_exit_step == 0)
                {
                    /* 必须先看到外侧；单独一个内侧探头可能只是车身偏移，不能当出口 */
                    if (exitOuter) hex_exit_cue++;
                    else           hex_exit_cue = 0;

                    if (hex_exit_cue >= HEX_EXIT_CONFIRM)
                    {
                        hex_exit_step = 1;
                        hex_exit_time = now;
                        hex_exit_cue = 0;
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
                    hex_state = 5;            /* 不再等 b2 或全白，直接出口转弯 */
                    hex_turn_start = now;
                    hex_exit_step = 0;
                    hex_exit_cue = 0;
                }
            }

        }
        /* ---------- 状态 4：顶点转弯 60 度（固定时间，不要求中心压线） ---------- */
        else if (hex_state == 4)
        {
            if ((uint32_t)(now - hex_turn_start) >= (uint32_t)HEX_VERTEX_MS)
            {
                hex_state = 3;
                hex_lock_until = now + HEX_LOCK_MS;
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

        /* 居中或偏一格都先按直线断路处理 */
        int centered_gap = (last_valid_error > -0.75f && last_valid_error < 0.75f);
        int straight_gap = (last_valid_error > -1.1f && last_valid_error < 1.1f);
        if (all_white)
        {
            if (white_cnt < 100) white_cnt++;
            error = straight_gap ? 0.0f : last_valid_error;
            derivative = 0.0f;
        }
        else
        {
            white_cnt = 0;
            error = Calculate_Error_Side(sensor, hex_ignore_side) / 100.0f;
            last_valid_error = error;
        }

        /* 微分d算法 */
        derivative = (error < 3.0f) ? (D_FILTER * derivative + (1.0f - D_FILTER) * (error - last_error)) : 0.0f;
        if (derivative >  D_CLAMP) derivative =  D_CLAMP;
        if (derivative < -D_CLAMP) derivative = -D_CLAMP;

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

        /*---------- 直角弯识别 ----------*/
        /* 外侧探头压线、中心离线、另一侧无黑；连续 2 帧确认 */
        int corner_right = (b4 && !b2 && !b1 && !b0);
        int corner_left  = (b0 && !b2 && !b3 && !b4);
        if (hex_state == 0 && !corner_turning && !wide_black &&
            now >= corner_cool_until && (corner_right || corner_left))
        {
            corner_cue_cnt++;
            if (corner_cue_cnt >= CORNER_CONFIRM)
            {
                corner_turning = 1;
                corner_dir = corner_right ? 1 : -1;
                corner_start_time = now;
                corner_recovering = 0;
                corner_cue_cnt = 0;
                white_cnt = 0;
                error = 0.0f;
                derivative = 0.0f;
            }
        }
        else
        {
            corner_cue_cnt = 0;
        }




        if (wide_black && sensor[0] == 0 && sensor[4] == 0)
        {
            if (!in_black) { in_black = 1; num_cross++; }
        }
        else
        {
            in_black = 0;
        }

        /* ---------- 计圈（新增）：每圈经过 CROSS_PER_LAP 次宽黑 ---------- */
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
        else if (hex_state == 3 || hex_state == 6)
        {
            state = LINE_FOLLOW;     /* 环内/出环回正阶段强制循线 */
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
                if (br > bl)      last_dir = 1;
                else if (bl > br) last_dir = -1;
                else              last_dir = 0;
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
        if (centered_gap)          Set_Motor(GAP_SPEED - MOTOR_BIAS,
                                             GAP_SPEED + MOTOR_BIAS, DEAD_PWM);
        else if (last_dir < 0)     Set_Motor(0, LOST_TURN_PWM, DEAD_PWM);
        else if (last_dir > 0)     Set_Motor(LOST_TURN_PWM, 0, DEAD_PWM);
        else                       Set_Motor(HOLD_SPEED - MOTOR_BIAS,
                                             HOLD_SPEED + MOTOR_BIAS, DEAD_PWM);
        break;
        case Corner_Turn:
        {
            uint32_t corner_ms = (uint32_t)(now - corner_start_time);
            int line_found = (b2 && !wide_black);   /* 中心重新压线 */

            /* 转够最短时间并且找到线，或者到了最长转时限 -> 结束 */
            if (corner_ms >= (uint32_t)CORNER_MAX_MS ||
                (corner_ms >= (uint32_t)CORNER_MIN_MS && line_found))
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

    /* ---------- 停车、显示成绩（基础部分 4b/4c） ---------- */
    Stop();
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
				  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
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
				  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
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
					  int fu = 0;    /*正负号判断*/
					  int sum = 0;
					  char order[20] = {0};    /*存储get a命令*/
					  int i = 0;
					  int T = 0;
					  while(HAL_UART_Receive(&huart1,&data,1,200)==HAL_OK)   /*200ms内没接收到数据则判断为发送结束*/
					  {

							  if (data>='0' && data<='9' )    /*输入的是数字*/
							  {
								  sum = sum*10 + (data - '0');     /*字符转换为整形*/
								  if (fu == 1 && T == 0 )    /*为负数*/
								  {
									  a = -sum;
									  sum = -sum;
									  T = 1;
								  }
								  else       /*为正数*/
								  {
									  a = sum;
								  }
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
							  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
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
							  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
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
								  Line_Follow_Run(1); /* 跑一圈，按键4返回 */
							  }
							  else
							  {
								  Line_Follow_Run(2); /* 跑两圈，按键4返回 */
							  }
						  }
					  }
				  }
			  }
			  else if (cursor == 3)   /*子菜单4：拓展功能（后面做，先留入口，按键4返回主菜单）*/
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
					  OLED_ShowString(0, 1, "Extension");
					  OLED_ShowString(0, 3, "key4: back");
					  OLED_Update();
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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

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
