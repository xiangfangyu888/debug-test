/* ============================================================================
 * host_hex_test.c —— 六边形元素判断模块（hexagon.h）PC 端回归测试
 *
 *  不依赖 HAL / 不依赖 main.c；直接喂入 gen_hex_seq.py 生成的掩码序列。
 *  覆盖：
 *    1) 六边形入口（东行直行穿过切点）只触发一次 ENTER，且时机在切点附近；
 *    2) 60°/45°/90° 弯、十字 不触发入口；
 *    3) 抖动（每帧每通道随机翻转 6%）下仍能稳定触发/不误触发；
 *    4) 完整周期：入口 -> 绕行(顶点序列) -> 出口 -> 重新武装；
 *    5) PRE 阶段要求主循环保持直行。
 *
 *  编译运行（MinGW / gcc）：
 *    gcc -std=gnu11 -Wall -Wextra -I. -I"..\car\Core\Inc" host_hex_test.c -o host_hex_test.exe
 *    .\host_hex_test.exe
 * ==========================================================================*/
#include "hexagon.h"
#include "hex_seq.h"

#include <stdio.h>
#include <stdlib.h>

static int g_checks = 0;
static int g_fails  = 0;

#define CHECK(cond, fmt, ...)                                                 \
    do {                                                                      \
        g_checks++;                                                           \
        if (!(cond)) {                                                        \
            g_fails++;                                                        \
            printf("  [FAIL] line %d: " fmt "\n", __LINE__, ##__VA_ARGS__);   \
        }                                                                     \
    } while (0)

/* 掩码 -> 原始电平：位为 1 表示压线(0)，否则白底(1) */
static void mask_to_raw(uint8_t mask, uint8_t raw[HEX_SENSOR_NUM])
{
    int i;
    for (i = 0; i < HEX_SENSOR_NUM; i++)
        raw[i] = ((mask >> i) & 1u) ? 0u : 1u;
}

/* 每帧每通道以 pct% 概率翻转（模拟传感器抖动） */
static void jitter_raw(uint8_t raw[HEX_SENSOR_NUM], int pct, unsigned *seed)
{
    int i;
    for (i = 0; i < HEX_SENSOR_NUM; i++)
    {
        *seed = *seed * 1103515245u + 12345u;
        if ((int)((*seed >> 16) % 100u) < pct) raw[i] = (uint8_t)(raw[i] ? 0u : 1u);
    }
}

typedef struct
{
    int enter_cnt;
    int enter_frame;
    int exit_cnt;
    int exit_frame;
} RunStat_t;

static RunStat_t run_seq(HexState_t *h, const uint8_t *seq, int n,
                         uint32_t *now, int jitter_pct, unsigned seed)
{
    RunStat_t st = { 0, -1, 0, -1 };
    int i;
    uint8_t raw[HEX_SENSOR_NUM];

    for (i = 0; i < n; i++)
    {
        mask_to_raw(seq[i], raw);
        if (jitter_pct > 0) jitter_raw(raw, jitter_pct, &seed);

        {
            HexEvent_t ev = Hex_Update(h, raw, *now);
            if (ev == HEX_EVT_ENTER)
            {
                if (st.enter_cnt == 0) st.enter_frame = i;
                st.enter_cnt++;
            }
            else if (ev == HEX_EVT_EXIT)
            {
                if (st.exit_cnt == 0) st.exit_frame = i;
                st.exit_cnt++;
            }
        }
        *now += 10;   /* 10ms 一帧 */
    }
    return st;
}

#define SEQ_LEN(a) ((int)(sizeof(a) / sizeof((a)[0])))

/* -------------------------------------------------------------------------
 * 1) 入口：直行穿过切点，应当且仅当触发一次 ENTER，时机在切点附近
 * -----------------------------------------------------------------------*/
static void test_tangent_entry(void)
{
    HexState_t h;
    uint32_t now = 0;
    RunStat_t st;

    printf("\n[1] 六边形入口（直行穿过切点）\n");
    Hex_Init(&h);
    st = run_seq(&h, k_seq_tangent, SEQ_LEN(k_seq_tangent), &now, 0, 1u);

    printf("    ENTER=%d 帧=%d  EXIT=%d  最终phase=%d\n",
           st.enter_cnt, st.enter_frame, st.exit_cnt, (int)h.phase);
    CHECK(st.enter_cnt == 1, "应恰好触发 1 次 ENTER，实际 %d 次", st.enter_cnt);
    CHECK(st.enter_frame >= 20 && st.enter_frame <= 40,
          "ENTER 时机应在切点附近(帧20~40)，实际第 %d 帧", st.enter_frame);
    CHECK(st.exit_cnt == 0, "直行通过不应产生 EXIT，实际 %d 次", st.exit_cnt);
    CHECK(h.phase == HEX_LOOP, "触发后应进入 LOOP，实际 phase=%d", (int)h.phase);
}

/* -------------------------------------------------------------------------
 * 2) 弯道/十字不应触发入口
 * -----------------------------------------------------------------------*/
static void test_no_false_entry(void)
{
    struct { const uint8_t *seq; int n; const char *name; } cases[] = {
        { k_seq_corner60, SEQ_LEN(k_seq_corner60), "60°弯(六边形顶点)" },
        { k_seq_corner45, SEQ_LEN(k_seq_corner45), "45°弯(135°)" },
        { k_seq_corner90, SEQ_LEN(k_seq_corner90), "90°弯" },
        { k_seq_cross,    SEQ_LEN(k_seq_cross),    "十字" },
        { k_seq_exit,     SEQ_LEN(k_seq_exit),     "出口序列(未在 LOOP 中)" },
    };
    int i;

    printf("\n[2] 弯道/十字/出口序列不应触发入口\n");
    for (i = 0; i < (int)(sizeof(cases) / sizeof(cases[0])); i++)
    {
        HexState_t h;
        uint32_t now = 0;
        RunStat_t st;
        Hex_Init(&h);
        st = run_seq(&h, cases[i].seq, cases[i].n, &now, 0, 1u);
        printf("    %-24s ENTER=%d EXIT=%d phase=%d\n",
               cases[i].name, st.enter_cnt, st.exit_cnt, (int)h.phase);
        CHECK(st.enter_cnt == 0, "%s 不应触发 ENTER，实际 %d 次",
              cases[i].name, st.enter_cnt);
        CHECK(st.exit_cnt == 0, "%s 不应触发 EXIT，实际 %d 次",
              cases[i].name, st.exit_cnt);
        CHECK(h.phase == HEX_IDLE, "%s 之后应回 IDLE，实际 phase=%d",
              cases[i].name, (int)h.phase);
    }
}

/* -------------------------------------------------------------------------
 * 3) 抖动：入口要稳定触发；弯道/十字不能误触发
 * -----------------------------------------------------------------------*/
static void test_jitter(void)
{
    int seed;
    int ok_entry = 0, ok_corner = 0, ok_cross = 0;
    const int RUNS = 30;

    printf("\n[3] 抖动鲁棒性（每帧每通道 6%% 翻转，%d 组）\n", RUNS);
    for (seed = 1; seed <= RUNS; seed++)
    {
        HexState_t h;
        uint32_t now = 0;
        RunStat_t st;

        Hex_Init(&h);
        st = run_seq(&h, k_seq_tangent, SEQ_LEN(k_seq_tangent), &now, 6, (unsigned)seed);
        if (st.enter_cnt == 1 && st.enter_frame >= 18 && st.enter_frame <= 45) ok_entry++;

        Hex_Init(&h);
        now = 0;
        st = run_seq(&h, k_seq_corner90, SEQ_LEN(k_seq_corner90), &now, 6, (unsigned)(seed + 100));
        if (st.enter_cnt == 0) ok_corner++;

        Hex_Init(&h);
        now = 0;
        st = run_seq(&h, k_seq_cross, SEQ_LEN(k_seq_cross), &now, 6, (unsigned)(seed + 200));
        if (st.enter_cnt == 0) ok_cross++;
    }
    printf("    入口正确触发 %d/%d，90°弯零误触发 %d/%d，十字零误触发 %d/%d\n",
           ok_entry, RUNS, ok_corner, RUNS, ok_cross, RUNS);
    CHECK(ok_entry >= 27, "抖动下入口触发成功率应 >=27/30，实际 %d/30", ok_entry);
    CHECK(ok_corner == RUNS, "90°弯不应误触发，实际 %d/%d 次干净", ok_corner, RUNS);
    CHECK(ok_cross == RUNS, "十字不应误触发，实际 %d/%d 次干净", ok_cross, RUNS);
}

/* -------------------------------------------------------------------------
 * 4) 完整周期：入口 -> 绕行(顶点序列) -> 出口 -> 重新武装
 * -----------------------------------------------------------------------*/
static void test_full_cycle(void)
{
    HexState_t h;
    uint32_t now = 0;
    RunStat_t st;
    int i;

    printf("\n[4] 完整周期：入口 -> 绕行 -> 出口 -> 重新武装\n");
    Hex_Init(&h);

    /* 入口段：触发 ENTER */
    st = run_seq(&h, k_seq_tangent, SEQ_LEN(k_seq_tangent), &now, 0, 1u);
    CHECK(st.enter_cnt == 1, "入口段应触发 1 次 ENTER，实际 %d", st.enter_cnt);

    /* 上到六边形边：喂 3 帧单线，让 ENTER -> LOOP */
    for (i = 0; i < 3; i++)
    {
        uint8_t raw[HEX_SENSOR_NUM];
        mask_to_raw(HEX_MASK_SINGLE, raw);
        (void)Hex_Update(&h, raw, now);
        now += 10;
    }
    CHECK(h.phase == HEX_LOOP, "上到六边形边后应处于 LOOP，实际 %d", (int)h.phase);

    /* 绕行：先喂 80 帧单线（>600ms 最小绕行时间），再喂一个 60° 顶点序列 */
    for (i = 0; i < 80; i++)
    {
        uint8_t raw[HEX_SENSOR_NUM];
        mask_to_raw(HEX_MASK_SINGLE, raw);
        (void)Hex_Update(&h, raw, now);
        now += 10;
    }
    st = run_seq(&h, k_seq_corner60, SEQ_LEN(k_seq_corner60), &now, 0, 1u);
    CHECK(st.exit_cnt == 0, "绕行中的 60° 顶点不应触发 EXIT，实际 %d", st.exit_cnt);
    CHECK(h.phase == HEX_LOOP, "顶点之后仍应在 LOOP，实际 %d", (int)h.phase);

    /* 出口：左侧收拢脉冲 -> EXIT */
    st = run_seq(&h, k_seq_exit, SEQ_LEN(k_seq_exit), &now, 0, 1u);
    printf("    出口段 EXIT=%d 帧=%d phase=%d\n", st.exit_cnt, st.exit_frame, (int)h.phase);
    CHECK(st.exit_cnt == 1, "出口应触发 1 次 EXIT，实际 %d", st.exit_cnt);
    CHECK(st.enter_cnt == 0, "出口段不应再次触发 ENTER，实际 %d", st.enter_cnt);
    CHECK(h.phase == HEX_REARM, "出口后应进入 REARM，实际 %d", (int)h.phase);

    /* 重新武装：40 帧单线（400ms > 300ms） */
    for (i = 0; i < 40; i++)
    {
        uint8_t raw[HEX_SENSOR_NUM];
        mask_to_raw(HEX_MASK_SINGLE, raw);
        (void)Hex_Update(&h, raw, now);
        now += 10;
    }
    CHECK(h.phase == HEX_IDLE, "冷却后应回 IDLE，实际 %d", (int)h.phase);
    CHECK(Hex_IsBusy(&h) == 0, "冷却后 Hex_IsBusy 应为 0");
}

/* -------------------------------------------------------------------------
 * 5) PRE 阶段：要求主循环保持直行、关闭直角弯判据
 * -----------------------------------------------------------------------*/
static void test_hold_straight(void)
{
    HexState_t h;
    uint32_t now = 0;
    int i;
    int seen_pre = 0, hold_ok = 1, block_ok = 1;

    printf("\n[5] PRE 阶段输出（保持直行 / 关闭直角弯）\n");
    Hex_Init(&h);
    for (i = 0; i < SEQ_LEN(k_seq_tangent); i++)
    {
        uint8_t raw[HEX_SENSOR_NUM];
        mask_to_raw(k_seq_tangent[i], raw);
        (void)Hex_Update(&h, raw, now);
        now += 10;
        if (h.phase == HEX_PRE)
        {
            seen_pre = 1;
            if (Hex_HoldStraight(&h) != 1) hold_ok = 0;
            if (Hex_BlockJunction(&h) != 1) block_ok = 0;
        }
    }
    printf("    PRE 出现过=%d  HoldStraight=%d  BlockJunction=%d\n",
           seen_pre, hold_ok, block_ok);
    CHECK(seen_pre == 1, "入口序列应经过 PRE 阶段");
    CHECK(hold_ok == 1, "PRE 阶段 Hex_HoldStraight 应恒为 1");
    CHECK(block_ok == 1, "PRE 阶段 Hex_BlockJunction 应恒为 1");
}

int main(void)
{
    printf("=== hexagon.h 六边形进入判断回归测试 ===\n");

    test_tangent_entry();
    test_no_false_entry();
    test_jitter();
    test_full_cycle();
    test_hold_straight();

    printf("\n=== 结果：%d 项检查，%d 项失败 ===\n", g_checks, g_fails);
    return (g_fails == 0) ? 0 : 1;
}
