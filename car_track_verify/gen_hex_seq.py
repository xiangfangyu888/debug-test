#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gen_hex_seq.py —— 按赛道尺寸生成 hexagon.h 的回归测试序列（掩码，1=压线，bit0=s0）

几何：赛道-尺寸版.pdf（3200x2400mm，线宽18mm），传感器间距22mm，线宽半宽9mm。
生成 car_track_verify/hex_seq.h，host_hex_test.c 直接 include。

用法：
    python gen_hex_seq.py
"""
import math

SP = 22.0     # 探头间距 mm
HW = 9.0      # 线宽半宽 mm（压线判定：探头中心到线中心距离 <= HW）
STEP = 4.0    # 每帧行程 mm（≈0.4 m/s × 10ms）

HEXA = [(1598, 610), (1979.1, 830), (1979.1, 1270), (1598, 1490), (1216.9, 1270), (1216.9, 830)]
HEXA_EDGES = [(HEXA[i][0], HEXA[i][1], HEXA[(i + 1) % 6][0], HEXA[(i + 1) % 6][1]) for i in range(6)]
MAIN_TOP = (680, 610, 2180, 610)


def seg_dist(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 == 0:
        return math.hypot(px - x1, py - y1)
    t = ((px - x1) * dx + (py - y1) * dy) / l2
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def mask_at(x, y, heading, segs):
    ch, sh = math.cos(heading), math.sin(heading)
    lx, ly = sh, -ch                      # 车体左侧单位向量（屏幕坐标 y 向下）
    m = 0
    for k in range(5):
        off = (2 - k) * SP
        d = min(seg_dist(x + lx * off, y + ly * off, *s) for s in segs)
        if d <= HW:
            m |= 1 << k
    return m


def scan(p0, heading, length, segs, back=0.0):
    dx, dy = math.cos(heading), math.sin(heading)
    out = []
    t = -back
    while t <= length:
        out.append(mask_at(p0[0] + dx * t, p0[1] + dy * t, heading, segs))
        t += STEP
    return out


def seq_tangent():
    # 东行直行穿过六边形 A 切点 (1598,610)
    return scan((1470, 610), 0.0, 260.0, [MAIN_TOP] + HEXA_EDGES)


def seq_corner60():
    # 六边形顶点 UR=(1979.1,830)，沿 T->UR 直行穿过（右转 60° 弯的“直行”参照）
    d = (0.8660254, 0.5)
    start = (1979.1 - 120 * d[0], 830 - 120 * d[1])
    return scan(start, math.atan2(d[1], d[0]), 240.0, HEXA_EDGES)


def seq_corner45():
    # (3035.6,1440) 右转 45°（135°内角），沿入射线直行穿过
    d = (0.7071068, -0.7071068)
    start = (3035.6 - 120 * d[0], 1440 - 120 * d[1])
    segs = [(2880, 1595.6, 3035.6, 1440), (3035.6, 1440, 3255.6, 1440)]
    return scan(start, math.atan2(d[1], d[0]), 240.0, segs)


def seq_corner90():
    # (2250,1210) 右转 90°，沿入射线（西行）直行穿过
    return scan((2370, 1210), math.pi, 240.0,
                [(2250, 830, 2250, 1210), (2250, 1210, 3120, 1210)])


def seq_cross():
    # 自交十字 (2650,1210)，西行直行穿过
    return scan((2770, 1210), math.pi, 240.0,
                [(2250, 1210, 3120, 1210), (2650, 830, 2650, 1595.6)])


def seq_exit():
    # 六边形 A 出口：沿 UL->T 边接近切点（主线从左侧汇入 = 左侧收拢脉冲）
    d = (1598 - 1216.9, 610 - 830)
    l = math.hypot(*d)
    d = (d[0] / l, d[1] / l)
    h = math.atan2(d[1], d[0])
    return scan((1598 - 130 * d[0], 610 - 130 * d[1]), h, 190.0, HEXA_EDGES + [MAIN_TOP])


def emit(name, seq, comment):
    lines = ["/* %s  (%d 帧, 每帧≈%.0fmm) */" % (comment, len(seq), STEP)]
    lines.append("static const uint8_t %s[] = {" % name)
    for i in range(0, len(seq), 16):
        chunk = ", ".join("0x%02X" % v for v in seq[i:i + 16])
        lines.append("    " + chunk + ",")
    lines.append("};")
    lines.append("")
    return "\n".join(lines)


def main():
    out = []
    out.append("/* 自动生成：gen_hex_seq.py。掩码 1=压线，bit0=s0。不要手改。 */")
    out.append("#ifndef __HEX_SEQ_H")
    out.append("#define __HEX_SEQ_H")
    out.append("#include <stdint.h>")
    out.append("")
    out.append(emit("k_seq_tangent", seq_tangent(),
                    "东行直行穿过六边形A切点：单线->s4外脉冲->s3内脉冲->切点单线->镜像"))
    out.append(emit("k_seq_corner60", seq_corner60(),
                    "六边形顶点(60°弯)直行穿过：只应出现 内->外 脉冲，不能触发入口"))
    out.append(emit("k_seq_corner45", seq_corner45(),
                    "45°右转(135°)直行穿过：不能触发入口"))
    out.append(emit("k_seq_corner90", seq_corner90(),
                    "90°右转直行穿过：不能触发入口"))
    out.append(emit("k_seq_cross", seq_cross(),
                    "十字直行穿过：全黑，不能触发入口"))
    out.append(emit("k_seq_exit", seq_exit(),
                    "六边形A出口：沿边接近切点，左侧 s0->s1 收拢脉冲（LOOP 中应判 EXIT）"))
    out.append("#endif /* __HEX_SEQ_H */")
    text = "\n".join(out) + "\n"
    with open("hex_seq.h", "w", encoding="utf-8") as f:
        f.write(text)
    print("written hex_seq.h, %d bytes" % len(text))


if __name__ == "__main__":
    main()
