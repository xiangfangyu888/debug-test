/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tracking.h
  * @brief   五路循迹传感器 —— 加权求位置偏差 + 比例(P)控制算法。
  *
  *  ---------------------------------------------------------------------------
  *  硬件约定（与 car.ioc / main.c 一致）：
  *    传感器：PA0 ~ PA4 共 5 路，从左到右依次为 0、1、2、3、4 号，输入上拉；
  *            传感器输出低电平(0) = 该探头压在黑线上，高电平(1) = 在白底上。
  *    电机  ：左轮 PB0/PB1  + TIM1_CH1 调速；右轮 PB10/PB11 + TIM1_CH2 调速。
  *    PWM   ：TIM1 预分频 71、周期 999；SYSCLK = HSI 8MHz，故计数时钟 8MHz/72 ≈ 111kHz，
  *            PWM 频率约 111Hz，比较值 0 ~ 999 对应占空比 0 ~ 100%。
  *
  *  ---------------------------------------------------------------------------
  *  算法原理：
  *    1) 给 5 个探头赋位置权重（左负右正，中间为 0）：
  *           探头号  :  0    1    2    3    4
  *           权重 w  : -2   -1    0   +1   +2
  *    2) 只有"压线"的探头参与计算，用加权平均（重心法）求偏差：
  *           pos = Σ(w_i × 压线_i) / Σ(压线_i) × 100
  *       结果范围 -200(线在最左侧) ~ +200(线在最右侧)，0 表示线在车身正中。
  *       多路同时压线时自动取平均，所以偏差是连续变化的，不会像原来那样
  *       在若干固定档位之间跳变。
  *    3) 位置式 P 控制：转向差速 steer = Kp × pos / 100。
  *       偏差越大 → 差速越大 → 回正越快（比例控制的核心）。
  *    4) 差速分配到左右轮（右电机略慢，用 TRACK_MOTOR_BIAS 补偿）：
  *           左轮 = 基础速度 - 电机补偿 + steer
  *           右轮 = 基础速度 + 电机补偿 - steer
  *       pos > 0（线偏右）时右轮减速、左轮加速 → 车头向右修正，反之同理。
  *    5) 丢线处理（5 路全白）：
  *           起跑前    ：停转等待，直到被放到线上；
  *           短时间丢线：沿用上一次的偏差，保持原转向冲过断线处和小弯道；
  *           长时间丢线：超过 TRACK_LINE_LOST_LIMIT 次后停转，防止乱跑。
  *
  *  ---------------------------------------------------------------------------
  *  调参建议（先调 Kp，再调速度和补偿）：
  *    - 直线左右抖动/画龙      → 减小 TRACK_KP，或减小 TRACK_BASE_SPEED；
  *    - 弯道跟不上、冲出赛道   → 增大 TRACK_KP；
  *    - 直线总是往一边偏       → 调整 TRACK_MOTOR_BIAS（右轮补偿值）；
  *    - 整体太快/太慢          → 调整 TRACK_BASE_SPEED。
  *    本文件不依赖 HAL，纯 C 实现，可放到 PC 上单独仿真测试。
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __TRACKING_H
#define __TRACKING_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>

/* Exported constants --------------------------------------------------------*/

/** 循迹探头数量（PA0 ~ PA4） */
#define TRACK_SENSOR_NUM        5

/** 探头"压线"时的电平：低电平 = 检测到黑线（改为 1 可适配高电平有效的探头） */
#define TRACK_SENSOR_ON         0

/** 定点放大倍数：用整数代替浮点，100 表示偏差分辨率为 0.01 个探头间距 */
#define TRACK_POS_SCALE         100

/** 比例系数 Kp：偏差 1.00 个探头间距 → 差速 120。
 *  偏差最大 ±2.00 → 差速最大 ±240，与原来手工档位(300/800 等)的力度相当 */
#define TRACK_KP                120

/** 转向差速限幅，防止一侧轮子速度过低/反转 */
#define TRACK_STEER_LIMIT       300

/** 基础速度（PWM 比较值，0 ~ 999）。520 是左右轮的平均速度 */
#define TRACK_BASE_SPEED        520

/** 电机补偿：右电机偏慢，直行时右轮比左轮快 20（即左 500 / 右 540，与原代码一致） */
#define TRACK_MOTOR_BIAS        20

/** PWM 比较值上限（对应 100% 占空比） */
#define TRACK_PWM_MAX           999

/** 允许连续丢线的次数：超过后停车。10ms 一次 → 30 次约 300ms */
#define TRACK_LINE_LOST_LIMIT   30

/** 主循环控制周期(ms)：10ms = 100Hz，与原来的 HAL_Delay(10) 一致 */
#define TRACK_LOOP_MS           10

/* Exported types ------------------------------------------------------------*/

/**
  * @brief  循迹算法的运行状态（在主函数里定义为局部变量并清零即可）
  */
typedef struct
{
    int16_t  pos;       /**< 最近一次有效的位置偏差(-200 ~ +200)，丢线时沿用 */
    uint16_t lost;      /**< 连续丢线次数，压到线后自动清零 */
    uint8_t  started;   /**< 0 = 还没压过线(未起跑)；1 = 已经压过线 */
} TrackState_t;

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  五路探头的权重表：从左到右依次为 -2、-1、0、+1、+2。
  *         左负右正，偏差为正表示黑线在车身右侧。
  */
static const int8_t s_track_weight[TRACK_SENSOR_NUM] = { -2, -1, 0, 1, 2 };

/**
  * @brief  循迹核心算法：加权求偏差 + 比例(P)控制。
  * @param  st        : 算法状态（需要由调用者清零初始化）
  * @param  raw       : 5 路探头的原始电平，raw[0] 最左、raw[4] 最右
  * @param  left_pwm  : 输出，左轮 PWM 比较值（正=前进，负=后退，0=停）
  * @param  right_pwm : 输出，右轮 PWM 比较值（正=前进，负=后退，0=停）
  * @retval 无
  * @note   本函数没有任何 HAL 调用，方便在 PC 上做纯逻辑测试。
  */
static void Track_Update(TrackState_t *st, const uint8_t raw[TRACK_SENSOR_NUM],
                         int16_t *left_pwm, int16_t *right_pwm)
{
    uint8_t i;
    uint8_t on_cnt = 0;         /* 压线的探头个数 */
    int32_t wsum   = 0;         /* 压线探头的权重之和 */
    int32_t pos;                /* 位置偏差，放大 100 倍 */
    int32_t steer;              /* P 控制算出的转向差速 */
    int32_t left, right;        /* 左右轮 PWM 中间值 */

    /* ---------- 1. 统计压线探头，并累加权重（加权：越靠边权重越大） ---------- */
    for (i = 0; i < TRACK_SENSOR_NUM; i++)
    {
        if (raw[i] == TRACK_SENSOR_ON)      /* 该探头检测到黑线 */
        {
            on_cnt++;
            wsum += s_track_weight[i];
        }
    }

    if (on_cnt > 0)
    {
        /* ---------- 2. 加权平均求位置偏差（重心法） ----------
         * 例如只有 1 号探头压线：pos = (-1)×100/1 = -100
         * 例如 2、3 号同时压线  ：pos = (0+1)×100/2 = +50
         * 五路全压线(十字/停车线)：pos = 0，按直行处理
         */
        pos = (wsum * TRACK_POS_SCALE) / (int32_t)on_cnt;

        st->pos     = (int16_t)pos;         /* 记录有效偏差，供丢线时沿用 */
        st->lost    = 0;                    /* 压到线，丢线计数清零 */
        st->started = 1;                    /* 已经压过线，可以起跑 */
    }
    else if (st->started == 0)
    {
        /* ---------- 3a. 起跑前就 5 路全白：原地待命，等待放上赛道 ---------- */
        *left_pwm  = 0;
        *right_pwm = 0;
        return;
    }
    else
    {
        /* ---------- 3b. 跑动中丢线 ---------- */
        st->lost++;
        if (st->lost > TRACK_LINE_LOST_LIMIT)
        {
            /* 丢线太久：停车，避免小车原地乱转或冲出场地 */
            st->pos    = 0;
            *left_pwm  = 0;
            *right_pwm = 0;
            return;
        }
        /* 短暂丢线（断线、传感器间隙）：沿用上次偏差，保持转向继续走 */
        pos = st->pos;
    }

    /* ---------- 4. P 控制：位置偏差 × Kp → 转向差速 ---------- */
    steer = ((int32_t)TRACK_KP * pos) / TRACK_POS_SCALE;
    if (steer > TRACK_STEER_LIMIT)      /* 限幅，防止转向过猛 */
    {
        steer = TRACK_STEER_LIMIT;
    }
    if (steer < -TRACK_STEER_LIMIT)
    {
        steer = -TRACK_STEER_LIMIT;
    }

    /* ---------- 5. 差速分配 ----------
     * pos > 0（线偏右）：左轮加速、右轮减速 → 车向右转；
     * pos < 0（线偏左）：左轮减速、右轮加速 → 车向左转；
     * pos = 0（正对线） ：左右轮为基础速度 ± 电机补偿，直线行驶。
     */
    left  = (int32_t)TRACK_BASE_SPEED - TRACK_MOTOR_BIAS + steer;
    right = (int32_t)TRACK_BASE_SPEED + TRACK_MOTOR_BIAS - steer;

    /* ---------- 6. 输出限幅到 0 ~ TRACK_PWM_MAX（本参数下不会逆转） ---------- */
    if (left > TRACK_PWM_MAX)
    {
        left = TRACK_PWM_MAX;
    }
    if (left < -TRACK_PWM_MAX)
    {
        left = -TRACK_PWM_MAX;
    }
    if (right > TRACK_PWM_MAX)
    {
        right = TRACK_PWM_MAX;
    }
    if (right < -TRACK_PWM_MAX)
    {
        right = -TRACK_PWM_MAX;
    }

    *left_pwm  = (int16_t)left;
    *right_pwm = (int16_t)right;
}

#ifdef __cplusplus
}
#endif

#endif /* __TRACKING_H */
