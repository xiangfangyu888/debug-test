/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    hexagon.h
  * @brief   六边形元素“进入 / 出口”判断（纯 C，不依赖 HAL，可 PC 端回归测试）
  *
  * 赛道（东行，六边形在车体右侧；传感器间距 22mm、线宽 18mm）：
  *   - 六边形 A：边长 440mm，切点 (1598,610)；六边形 B：边长 500mm，切点 (1332,2590)。
  *   - 直线上通常只有 s2 压线；出现两路黑 = 附近有第二条线。
  *
  * 直行穿过切点时的掩码序列：0x14 外侧 -> 0x0C 内侧 -> 0x04 单线（±20mm 内）。
  *   入口 = 右侧“外→内”收拢脉冲；出口 = 左侧“外→内”（0x05 -> 0x06）。
  *   普通弯道是“内→外”扩散，十字是全黑，可与入口区分。
  *
  * 状态机：IDLE -> PRE(保持直行) -> ENTER(右转入环) -> LOOP -> REARM -> IDLE
  * 抗抖动：每通道 5 帧取 3 投票；全白帧忽略；PRE 阶段连续异常才撤销候选。
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __HEXAGON_H
#define __HEXAGON_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ---------------------------------------------------------------------------
 * 可调参数
 * -------------------------------------------------------------------------*/
/** 循迹探头数量（PA0 ~ PA4） */
#define HEX_SENSOR_NUM          5
/** 起判前需要的连续直道帧数（中心压线且没有右侧第二条线） */
#define HEX_BASE_FRAMES         4
/** PRE 阶段最长等待（外脉冲 -> 内脉冲 -> 回到单线），单位 ms */
#define HEX_PRE_TIMEOUT_MS      300
/** ENTER 阶段：连续多少帧单线判定“已经上到六边形边” */
#define HEX_ENTER_DONE_FRAMES   2
/** ENTER 阶段最长超时，单位 ms */
#define HEX_ENTER_TIMEOUT_MS    500
/** LOOP 阶段：至少绕行多久才允许识别出口（防刚入环就误判），单位 ms */
#define HEX_LOOP_MIN_MS         600
/** LOOP 阶段安全超时，单位 ms（防止出口一直判不到而永久锁死） */
#define HEX_LOOP_TIMEOUT_MS     15000
/** 出口后重新武装：连续单线帧数与冷却时间 */
#define HEX_REARM_FRAMES        10
#define HEX_REARM_MS            300
/** PRE 阶段容忍的连续异常帧数（超过则撤销候选） */
#define HEX_PRE_BAD_TOL         2

/* 掩码（1 = 压线，bit0 = s0 = 车体最左侧） */
#define HEX_MASK_NONE           0x00u   /* 全白 */
#define HEX_MASK_SINGLE         0x04u   /* s2：单线居中 */

/* ---------------------------------------------------------------------------
 * 类型
 * -------------------------------------------------------------------------*/
typedef enum
{
    HEX_IDLE = 0,   /**< 不在六边形元素上（正常直道） */
    HEX_PRE,        /**< 检测到入口收拢脉冲，保持直行等待切点 */
    HEX_ENTER,      /**< 正在右转入环 */
    HEX_LOOP,       /**< 正在绕六边形 */
    HEX_REARM       /**< 出口后冷却/重新武装 */
} HexPhase_t;

typedef enum
{
    HEX_EVT_NONE = 0,   /**< 无事件 */
    HEX_EVT_ENTER,      /**< 该右转入环了（主循环执行定时右转） */
    HEX_EVT_EXIT        /**< 已回到主线（可清 D 项/结束绕行） */
} HexEvent_t;

typedef struct
{
    uint8_t  phase;                   /**< HexPhase_t */
    uint8_t  hist[HEX_SENSOR_NUM][5]; /**< 每通道 5 帧原始值(0=黑) */
    uint8_t  hist_idx;
    uint8_t  hist_n;
    uint32_t t_phase;                 /**< 进入当前阶段的时刻(ms) */
    uint16_t base_cnt;                /**< 连续直道帧数 */
    uint8_t  r_outer, r_inner;        /**< 入口脉冲（右侧）已见标记 */
    uint8_t  l_outer, l_inner;        /**< 出口脉冲（左侧）已见标记 */
    uint8_t  single_cnt;              /**< 当前阶段连续单线帧数 */
    uint8_t  clean_cnt;               /**< REARM 阶段连续单线帧数 */
    uint8_t  bad_cnt;                 /**< PRE 阶段连续异常帧数 */
    uint8_t  last_mask;               /**< 最近一次滤波后的黑位图（调试用） */
} HexState_t;

/* ---------------------------------------------------------------------------
 * 内部工具（static，仅本头文件使用）
 * -------------------------------------------------------------------------*/

/** 右侧外侧脉冲：s2+s4 压线、s3 白（容忍 s0/s1 抖动） */
static uint8_t Hex_IsROuter(uint8_t m)
{
    return ((m & 0x14u) == 0x14u && (m & 0x08u) == 0u) ? 1u : 0u;
}

/** 右侧内侧脉冲：s2+s3 压线、s4 白（容忍 s0/s1 抖动） */
static uint8_t Hex_IsRInner(uint8_t m)
{
    return ((m & 0x0Cu) == 0x0Cu && (m & 0x10u) == 0u) ? 1u : 0u;
}

/** 左侧外侧脉冲（出口）：s0+s2 压线、s1 白（容忍 s3/s4 抖动） */
static uint8_t Hex_IsLOuter(uint8_t m)
{
    return ((m & 0x05u) == 0x05u && (m & 0x02u) == 0u) ? 1u : 0u;
}

/** 左侧内侧脉冲（出口）：s1+s2 压线、s0 白（容忍 s3/s4 抖动） */
static uint8_t Hex_IsLInner(uint8_t m)
{
    return ((m & 0x06u) == 0x06u && (m & 0x01u) == 0u) ? 1u : 0u;
}

/** 中心是否压线（s2 黑），用于基线/单线判定 */
static uint8_t Hex_HasCenter(uint8_t m)
{
    return (m & HEX_MASK_SINGLE) ? 1u : 0u;
}

/** 是否为“宽黑”（>=4 路同时压线，如十字/黑区） */
static uint8_t Hex_IsWide(uint8_t m)
{
    uint8_t i, n = 0;
    for (i = 0; i < HEX_SENSOR_NUM; i++)
    {
        if (m & (uint8_t)(1u << i)) n++;
    }
    return (n >= 4) ? 1u : 0u;
}

static void Hex_Init(HexState_t *h)
{
    uint8_t i, k;
    h->phase = HEX_IDLE;
    h->hist_idx = 0;
    h->hist_n = 0;
    h->t_phase = 0;
    h->base_cnt = 0;
    h->r_outer = h->r_inner = 0;
    h->l_outer = h->l_inner = 0;
    h->single_cnt = 0;
    h->clean_cnt = 0;
    h->bad_cnt = 0;
    h->last_mask = 0;
    for (i = 0; i < HEX_SENSOR_NUM; i++)
    {
        for (k = 0; k < 5; k++) h->hist[i][k] = 1;   /* 初始按白底 */
    }
}

/** 相位是否处于六边形元素中（PRE/ENTER/LOOP）：可用来冻结黑区计数 */
static inline uint8_t Hex_IsBusy(const HexState_t *h)
{
    return (h->phase == HEX_PRE || h->phase == HEX_ENTER || h->phase == HEX_LOOP) ? 1u : 0u;
}

/** PRE 阶段：要求主循环保持直行（并清零 D 项） */
static inline uint8_t Hex_HoldStraight(const HexState_t *h)
{
    return (h->phase == HEX_PRE) ? 1u : 0u;
}

/** PRE/ENTER 阶段：建议暂时关闭直角弯判据，避免抢帧 */
static inline uint8_t Hex_BlockJunction(const HexState_t *h)
{
    return (h->phase == HEX_PRE || h->phase == HEX_ENTER) ? 1u : 0u;
}

/** 每通道 5 帧取 3 投票，返回稳定黑位图（1 = 压线）：可滤掉 1~2 帧毛刺 */
static uint8_t Hex_Filter(HexState_t *h, const uint8_t raw[HEX_SENSOR_NUM])
{
    uint8_t i, k, m = 0, blacks;

    for (i = 0; i < HEX_SENSOR_NUM; i++) h->hist[i][h->hist_idx] = raw[i];
    h->hist_idx = (uint8_t)((h->hist_idx + 1) % 5);
    if (h->hist_n < 5) h->hist_n++;

    for (i = 0; i < HEX_SENSOR_NUM; i++)
    {
        if (h->hist_n < 5)
        {
            if (h->hist[i][0] == 0) m |= (uint8_t)(1u << i);
            continue;
        }
        blacks = 0;
        for (k = 0; k < 5; k++)
        {
            if (h->hist[i][k] == 0) blacks++;
        }
        if (blacks >= 3) m |= (uint8_t)(1u << i);
    }
    return m;
}

/**
  * @brief  六边形元素状态机，每 10ms 调用一次。
  * @param  h       : 模块状态（Hex_Init 初始化）
  * @param  raw     : 5 路原始电平，raw[0] 最左、raw[4] 最右；0 = 压线（与硬件一致）
  * @param  now_ms  : 当前毫秒时刻（HAL_GetTick()）
  * @retval HEX_EVT_ENTER / HEX_EVT_EXIT / HEX_EVT_NONE
  */
static HexEvent_t Hex_Update(HexState_t *h, const uint8_t raw[HEX_SENSOR_NUM], uint32_t now_ms)
{
    uint8_t m = Hex_Filter(h, raw);
    HexEvent_t ev = HEX_EVT_NONE;

    h->last_mask = m;

    switch (h->phase)
    {
    /* ------------------------------------------------------------------
     * IDLE：在直道上等待“右侧外脉冲”
     * ---------------------------------------------------------------- */
    case HEX_IDLE:
        if (Hex_IsWide(m) || m == HEX_MASK_NONE)
        {
            h->base_cnt = 0;
        }
        else if (Hex_IsROuter(m))
        {
            /* 右侧外脉冲：直道基线足够才起判 */
            if (h->base_cnt >= HEX_BASE_FRAMES)
            {
                h->phase = HEX_PRE;
                h->t_phase = now_ms;
                h->r_outer = 1;
                h->r_inner = 0;
                h->single_cnt = 0;
                h->bad_cnt = 0;
                h->base_cnt = 0;
            }
            else
            {
                h->base_cnt = 0;
            }
        }
        else if (m & 0x08u)
        {
            /* 右侧出现内侧/宽脉冲（s3 黑）：更像弯道，清零基线 */
            h->base_cnt = 0;
        }
        else if (Hex_HasCenter(m))
        {
            /* 中心压线、且没有右侧第二条线：仍算直道基线 */
            if (h->base_cnt < 0xFFFFu) h->base_cnt++;
        }
        else
        {
            h->base_cnt = 0;
        }
        break;

    /* ------------------------------------------------------------------
     * PRE：已见右侧外脉冲，保持直行，等内脉冲 + 回到单线（≈切点）
     * ---------------------------------------------------------------- */
    case HEX_PRE:
        if (Hex_IsROuter(m))
        {
            /* 外脉冲持续/抖动重复：继续等 */
            h->bad_cnt = 0;
        }
        else if (Hex_IsRInner(m))
        {
            h->r_inner = 1;
            h->single_cnt = 0;
            h->bad_cnt = 0;
        }
        else if (m == HEX_MASK_NONE)
        {
            /* 全白：线夹在探头之间，忽略该帧 */
        }
        else if (Hex_HasCenter(m))
        {
            /* 中心仍有线（含抖动到 s0/s1 的情况） */
            h->single_cnt++;
            h->bad_cnt = 0;
            if (h->r_inner && h->single_cnt >= 1)
            {
                /* 内侧脉冲结束、回到单线 ≈ 切点：该右转入环了 */
                ev = HEX_EVT_ENTER;
                h->phase = HEX_ENTER;
                h->t_phase = now_ms;
                h->single_cnt = 0;
                h->r_outer = h->r_inner = 0;
            }
            else if (!h->r_inner && h->single_cnt > 3)
            {
                /* 只见外脉冲就恢复单线：不是入口 */
                h->phase = HEX_IDLE;
                h->r_outer = 0;
                h->base_cnt = 0;
            }
        }
        else
        {
            /* 中心丢失（右侧弯道/十字等）：连续异常才撤销，容忍偶发毛刺 */
            if (++h->bad_cnt >= HEX_PRE_BAD_TOL)
            {
                h->phase = HEX_IDLE;
                h->r_outer = h->r_inner = 0;
                h->bad_cnt = 0;
                h->base_cnt = 0;
            }
        }

        if (h->phase == HEX_PRE && (uint32_t)(now_ms - h->t_phase) > HEX_PRE_TIMEOUT_MS)
        {
            h->phase = HEX_IDLE;
            h->r_outer = h->r_inner = 0;
            h->bad_cnt = 0;
            h->base_cnt = 0;
        }
        break;

    /* ------------------------------------------------------------------
     * ENTER：主循环正在执行定时右转；等线重新回到中心，或超时
     * ---------------------------------------------------------------- */
    case HEX_ENTER:
        if (m == HEX_MASK_SINGLE) h->single_cnt++;
        else if (m != HEX_MASK_NONE) h->single_cnt = 0;

        if (h->single_cnt >= HEX_ENTER_DONE_FRAMES ||
            (uint32_t)(now_ms - h->t_phase) > HEX_ENTER_TIMEOUT_MS)
        {
            h->phase = HEX_LOOP;
            h->t_phase = now_ms;
            h->l_outer = h->l_inner = 0;
        }
        break;

    /* ------------------------------------------------------------------
     * LOOP：正常循迹绕六边形，只等出口的左侧收拢脉冲
     * ---------------------------------------------------------------- */
    case HEX_LOOP:
        if (Hex_IsLOuter(m))
        {
            h->l_outer = 1;
        }
        else if (Hex_IsLInner(m))
        {
            if (h->l_outer) h->l_inner = 1;
        }
        else if (m == HEX_MASK_SINGLE)
        {
            if (h->l_outer && h->l_inner &&
                (uint32_t)(now_ms - h->t_phase) >= HEX_LOOP_MIN_MS)
            {
                ev = HEX_EVT_EXIT;
                h->phase = HEX_REARM;
                h->t_phase = now_ms;
                h->clean_cnt = 0;
                h->l_outer = h->l_inner = 0;
            }
        }
        else if (m != HEX_MASK_NONE)
        {
            /* 其它图案打断出口脉冲序列 */
            h->l_outer = h->l_inner = 0;
        }

        if (h->phase == HEX_LOOP &&
            (uint32_t)(now_ms - h->t_phase) > HEX_LOOP_TIMEOUT_MS)
        {
            /* 安全兜底：出口一直没判到，强制回到武装流程 */
            h->phase = HEX_REARM;
            h->t_phase = now_ms;
            h->clean_cnt = 0;
            h->l_outer = h->l_inner = 0;
        }
        break;

    /* ------------------------------------------------------------------
     * REARM：出口后等一段“干净直道”再重新武装
     * ---------------------------------------------------------------- */
    case HEX_REARM:
        if (m == HEX_MASK_SINGLE) h->clean_cnt++;
        else if (m != HEX_MASK_NONE) h->clean_cnt = 0;

        if (h->clean_cnt >= HEX_REARM_FRAMES &&
            (uint32_t)(now_ms - h->t_phase) >= HEX_REARM_MS)
        {
            h->phase = HEX_IDLE;
            h->base_cnt = 0;
        }
        break;

    default:
        h->phase = HEX_IDLE;
        break;
    }

    return ev;
}

#ifdef __cplusplus
}
#endif

#endif /* __HEXAGON_H */