#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""car_sim.py —— 赛道 + main.c 控制 + hexagon.h 判断的闭环仿真（参数化 + 报告）。"""
import argparse
import math
import os

SP = 22.0
LW_HALF = 9.0

MAIN = [
    (2300.0, 610.0), (3120.0, 610.0), (3236.8, 633.6), (3332.1, 697.9),
    (3396.4, 793.2), (3420.0, 910.0), (3396.4, 1026.8), (3332.1, 1122.1),
    (3236.8, 1186.4), (3120.0, 1210.0), (2250.0, 1210.0), (2250.0, 830.0),
    (2650.0, 830.0), (2650.0, 1595.6), (2880.0, 1595.6), (3035.6, 1440.0),
    (3255.6, 1440.0), (3411.1, 1595.6), (3411.1, 1815.6), (3255.6, 1971.1),
    (3035.6, 1971.1), (2880.0, 1815.6), (2650.0, 1815.6), (2650.0, 2200.0),
    (3350.0, 2200.0), (3350.0, 2590.0), (3130.0, 2590.0), (2960.0, 2420.0),
    (2790.0, 2590.0), (2620.0, 2420.0), (2450.0, 2590.0), (2205.0, 2590.0),
    (2205.0, 1430.0), (2430.0, 1430.0), (2430.0, 1710.0), (1985.0, 1710.0),
    (1985.0, 2590.0), (770.0, 2590.0), (735.0, 2582.9), (706.4, 2563.6),
    (687.1, 2535.0), (680.0, 2500.0), (680.0, 610.0), (2180.0, 610.0),
]
HEXA = [(1598.0, 610.0), (1979.1, 830.0), (1979.1, 1270.0), (1598.0, 1490.0),
        (1216.9, 1270.0), (1216.9, 830.0)]
HEXB = [(1332.0, 1590.0), (1765.0, 1840.0), (1765.0, 2340.0), (1332.0, 2590.0),
        (899.0, 2340.0), (899.0, 1840.0)]
BAR = [(2590.0, 1400.0), (2710.0, 1400.0)]


def closed_edges(poly):
    return [(poly[i][0], poly[i][1], poly[(i + 1) % len(poly)][0], poly[(i + 1) % len(poly)][1])
            for i in range(len(poly))]


TAPE = ([(MAIN[i][0], MAIN[i][1], MAIN[i + 1][0], MAIN[i + 1][1]) for i in range(len(MAIN) - 1)]
        + closed_edges(HEXA) + closed_edges(HEXB) + [(BAR[0][0], BAR[0][1], BAR[1][0], BAR[1][1])])

# 主线弧长参数（用于“跑到了哪里”）
ARC = [0.0]
for i in range(len(MAIN) - 1):
    ARC.append(ARC[-1] + math.hypot(MAIN[i + 1][0] - MAIN[i][0], MAIN[i + 1][1] - MAIN[i][1]))
ROUTE_LEN = ARC[-1]


def seg_dist(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 == 0.0:
        return math.hypot(px - x1, py - y1)
    t = ((px - x1) * dx + (py - y1) * dy) / l2
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def track_dist(x, y):
    best = 1e9
    for s in TAPE:
        d = seg_dist(x, y, *s)
        if d < best:
            best = d
    return best


def progress_of(x, y):
    best_d, best_p = 1e9, 0.0
    for i in range(len(MAIN) - 1):
        x1, y1 = MAIN[i]
        x2, y2 = MAIN[i + 1]
        dx, dy = x2 - x1, y2 - y1
        l2 = dx * dx + dy * dy
        if l2 == 0:
            continue
        t = ((x - x1) * dx + (y - y1) * dy) / l2
        t = max(0.0, min(1.0, t))
        px, py = x1 + t * dx, y1 + t * dy
        d = math.hypot(x - px, y - py)
        if d < best_d:
            best_d = d
            best_p = ARC[i] + t * math.sqrt(l2)
    return best_p, best_d


def read_sensor(x, y, h):
    ch, sh = math.cos(h), math.sin(h)
    lx, ly = sh, -ch
    raw = []
    for k in range(5):
        off = (2 - k) * SP
        d = track_dist(x + lx * off, y + ly * off)
        raw.append(0 if d <= LW_HALF else 1)
    return raw


class HexState:
    IDLE, PRE, ENTER, LOOP, REARM = 0, 1, 2, 3, 4
    EVT_NONE, EVT_ENTER, EVT_EXIT = 0, 1, 2

    def __init__(self):
        self.phase = self.IDLE
        self.hist = [[1] * 5 for _ in range(5)]
        self.idx = 0
        self.n = 0
        self.t_phase = 0
        self.base_cnt = 0
        self.r_out = self.r_in = 0
        self.l_out = self.l_in = 0
        self.single_cnt = 0
        self.clean_cnt = 0
        self.bad_cnt = 0
        self.last_mask = 0

    @staticmethod
    def has_center(m):
        return 1 if (m & 0x04) else 0

    @staticmethod
    def is_r_outer(m):
        return 1 if ((m & 0x14) == 0x14 and (m & 0x08) == 0) else 0

    @staticmethod
    def is_r_inner(m):
        return 1 if ((m & 0x0C) == 0x0C and (m & 0x10) == 0) else 0

    @staticmethod
    def is_l_outer(m):
        return 1 if ((m & 0x05) == 0x05 and (m & 0x02) == 0) else 0

    @staticmethod
    def is_l_inner(m):
        return 1 if ((m & 0x06) == 0x06 and (m & 0x01) == 0) else 0

    @staticmethod
    def is_wide(m):
        return 1 if bin(m).count("1") >= 4 else 0

    def filter(self, raw):
        for i in range(5):
            self.hist[i][self.idx] = raw[i]
        self.idx = (self.idx + 1) % 5
        if self.n < 5:
            self.n += 1
        m = 0
        for i in range(5):
            if self.n < 5:
                if self.hist[i][0] == 0:
                    m |= 1 << i
            else:
                if sum(1 for k in range(5) if self.hist[i][k] == 0) >= 3:
                    m |= 1 << i
        return m

    def busy(self):
        return self.phase in (self.PRE, self.ENTER, self.LOOP)

    def hold(self):
        return self.phase == self.PRE

    def block_junction(self):
        return self.phase in (self.PRE, self.ENTER)

    def update(self, raw, now):
        m = self.filter(raw)
        self.last_mask = m
        ev = self.EVT_NONE
        if self.phase == self.IDLE:
            if self.is_wide(m) or m == 0:
                self.base_cnt = 0
            elif self.is_r_outer(m):
                if self.base_cnt >= 4:
                    self.phase = self.PRE
                    self.t_phase = now
                    self.r_out, self.r_in = 1, 0
                    self.single_cnt = 0
                    self.bad_cnt = 0
                    self.base_cnt = 0
                else:
                    self.base_cnt = 0
            elif m & 0x08:
                self.base_cnt = 0
            elif self.has_center(m):
                self.base_cnt = min(self.base_cnt + 1, 0xFFFF)
            else:
                self.base_cnt = 0
        elif self.phase == self.PRE:
            if self.is_r_outer(m):
                self.bad_cnt = 0
            elif self.is_r_inner(m):
                self.r_in = 1
                self.single_cnt = 0
                self.bad_cnt = 0
            elif m == 0:
                pass
            elif self.has_center(m):
                self.single_cnt += 1
                self.bad_cnt = 0
                if self.r_in and self.single_cnt >= 1:
                    ev = self.EVT_ENTER
                    self.phase = self.ENTER
                    self.t_phase = now
                    self.single_cnt = 0
                    self.r_out = self.r_in = 0
                elif (not self.r_in) and self.single_cnt > 3:
                    self.phase = self.IDLE
                    self.r_out = 0
                    self.base_cnt = 0
            else:
                self.bad_cnt += 1
                if self.bad_cnt >= 2:
                    self.phase = self.IDLE
                    self.r_out = self.r_in = 0
                    self.bad_cnt = 0
                    self.base_cnt = 0
            if self.phase == self.PRE and (now - self.t_phase) > 300:
                self.phase = self.IDLE
                self.r_out = self.r_in = 0
                self.bad_cnt = 0
                self.base_cnt = 0
        elif self.phase == self.ENTER:
            if m == 0x04:
                self.single_cnt += 1
            elif m != 0:
                self.single_cnt = 0
            if self.single_cnt >= 2 or (now - self.t_phase) > 500:
                self.phase = self.LOOP
                self.t_phase = now
                self.l_out = self.l_in = 0
        elif self.phase == self.LOOP:
            if self.is_l_outer(m):
                self.l_out = 1
            elif self.is_l_inner(m):
                if self.l_out:
                    self.l_in = 1
            elif m == 0x04:
                if self.l_out and self.l_in and (now - self.t_phase) >= 600:
                    ev = self.EVT_EXIT
                    self.phase = self.REARM
                    self.t_phase = now
                    self.clean_cnt = 0
                    self.l_out = self.l_in = 0
            elif m != 0:
                self.l_out = self.l_in = 0
            if self.phase == self.LOOP and (now - self.t_phase) > 15000:
                self.phase = self.REARM
                self.t_phase = now
                self.clean_cnt = 0
                self.l_out = self.l_in = 0
        elif self.phase == self.REARM:
            if m == 0x04:
                self.clean_cnt += 1
            elif m != 0:
                self.clean_cnt = 0
            if self.clean_cnt >= 10 and (now - self.t_phase) >= 300:
                self.phase = self.IDLE
                self.base_cnt = 0
        return ev


class Controller:
    def __init__(self, kp=25, kd=1800, d_clamp=0.0, base_speed=300, low_speed=150,
                 turn_boost=150, turn_boost_k=240, no_turn_state=False):
        self.error = 0.0
        self.last_error = 0.0
        self.Kp, self.Kd = kp, kd
        self.corner_cool_ms = 0.0
        self.corner_stable = 0
        self.corner_cool_until = 0.0
        self.corner_ok = 0
        self.finish_white = 0
        self.finish_armed = 0
        self.hex_entries = 0
        self.sym_arm = 0
        self.stable_ignore_white = 0
        self.stable_not_junction = 0
        self.corner_need_frames = 0
        self.junc_cnt = 0
        self.junc_ok = 0
        self.stable_bad_tol = 0
        self.stable_bad = 0
        self.hex_entry_min = 0
        self.hex_entry_fast = 0
        self.hex_entry_slow = 0
        self.hex_loop_force_right = 0
        self.corner_confirm = 0
        self.pending_dir = 0
        self.pending_t = 0
        self.far_age = 0
        self.junc_far = 0
        self.no_far_gate = 1
        self.d_clamp = d_clamp
        self.no_turn_state = no_turn_state
        self.D_FILTER = 0.5
        self.MOTOR_BIAS = 20
        self.DEAD_PWM = 200
        self.TURN_BOOST = turn_boost
        self.TURN_BOOST_K = turn_boost_k
        self.BASE_SPEED = base_speed
        self.low_speed = low_speed
        self.state = 1
        self.started = 0
        self.derivative = 0.0
        self.last_dir = 0
        self.in_black = 0
        self.black_episodes = 0
        self.white_cnt = 0
        self.WHITE_HOLD = 20
        self.TURN_TIME, self.TURN_MIN = 600, 80
        self.TURN_FAST, self.TURN_SLOW = 500, 0
        self.turn_min_cur = self.TURN_MIN
        self.turn_fast_cur = self.TURN_FAST
        self.turn_slow_cur = self.TURN_SLOW
        self.turning = 0
        self.turn_dir = 0
        self.turn_start_time = 0
        self.turn_max = self.TURN_TIME
        self.turn_timed = 0
        self.hex = HexState()
        self.hex_evt = HexState.EVT_NONE
        self.hex_busy = 0
        self.hex_hold = 0
        self.pwm_l = self.pwm_r = 0
        self.steer = 0
        self.finish = 0
        self.events = []
        self.d_sat = 0  # D 项导致的饱和帧数

    def calc_error(self, s):
        w = [-2, -1, 0, 1, 2]
        total = num = 0
        wmin, wmax = 99, -99
        for i in range(5):
            if s[i] == 0:
                total += w[i]
                num += 1
                wmin = min(wmin, w[i])
                wmax = max(wmax, w[i])
        if num == 0:
            return int(self.last_error * 100) if self.white_cnt < self.WHITE_HOLD else 300
        if num == 5:
            return 0
        if num >= 3 and (wmin >= 0 or wmax <= 0):
            return (wmin if wmin < 0 else wmax) * 100
        return int(total * 100 / num)

    def set_motor(self, l, r):
        if l > 0:
            l += self.DEAD_PWM
        if r > 0:
            r += self.DEAD_PWM
        if l < 0:
            l = 0
        if l > 999:
            l = 999
        if r < 0:
            r = 0
        if r > 999:
            r = 999
        self.pwm_l, self.pwm_r = l, r

    def step(self, s, now):
        self.hex_evt = HexState.EVT_NONE
        all_white = 1 if all(v == 1 for v in s) else 0
        black_num = sum(1 for v in s if v == 0)
        wide_black = 1 if black_num >= 4 else 0
        if self.started:
            self.hex_evt = self.hex.update(s, now)
        self.hex_busy = 1 if self.hex.busy() else 0
        self.hex_hold = 1 if self.hex.hold() else 0
        if self.hex_evt == HexState.EVT_ENTER:
            self.turning = 1
            self.turn_dir = +1
            self.turn_start_time = now
            self.turn_min_cur = self.hex_entry_min if self.hex_entry_min > 0 else self.TURN_MIN
            self.turn_fast_cur = self.hex_entry_fast if self.hex_entry_fast > 0 else self.TURN_FAST
            self.turn_slow_cur = self.hex_entry_slow if self.hex_entry_slow > 0 else self.TURN_SLOW
            self.hex_entries += 1
            if self.hex_entries >= 2:
                self.finish_armed = 1
            self.events.append((now, "HEX_ENTER"))
        elif self.hex_evt == HexState.EVT_EXIT:
            self.last_error = 0.0
            self.derivative = 0.0
            self.events.append((now, "HEX_EXIT"))
        if all_white:
            self.white_cnt = min(self.white_cnt + 1, 1000)
        else:
            self.white_cnt = 0
        lost_line = 1 if self.white_cnt >= self.WHITE_HOLD else 0
        self.error = self.calc_error(s) / 100.0
        self.derivative = (self.D_FILTER * self.derivative + (1 - self.D_FILTER) * (self.error - self.last_error)) if self.error < 3.0 else 0.0
        if self.d_clamp > 0:
            self.derivative = max(-self.d_clamp, min(self.d_clamp, self.derivative))
        far_age_prev = self.far_age
        if s[0] == 0 or s[4] == 0:
            self.far_age = 0
        else:
            self.far_age = min(self.far_age + 1, 100)
        if ((s[0] == 0 and s[1] == 0) or (s[3] == 0 and s[4] == 0)):
            if self.junc_cnt == 0:
                self.junc_far = far_age_prev
                self.junc_ok = self.corner_ok      # 进入路口前积累的稳定帧数
            self.junc_cnt += 1
        else:
            self.junc_cnt = 0
        lt = (s[0] == 0 and s[1] == 0)
        rt = (s[3] == 0 and s[4] == 0)
        can_arm = (self.turning == 0 and self.started == 1 and not wide_black
                   and (now >= self.corner_cool_until)
                   and ((self.junc_ok if self.corner_need_frames > 0 else self.corner_ok) >= self.corner_stable)
                   and (self.corner_need_frames == 0 or self.junc_cnt >= self.corner_need_frames)
                   and (self.no_far_gate == 0 or self.junc_far >= 5))
        if self.corner_confirm:
            can_arm2 = (self.turning == 0 and self.started == 1 and not wide_black
                        and (now >= self.corner_cool_until)
                        and self.corner_ok >= self.corner_stable)
            if wide_black:
                self.pending_dir = 0
            if self.pending_dir != 0:
                side_ok = ((self.pending_dir > 0 and rt) or (self.pending_dir < 0 and lt))
                if side_ok and s[2] != 0 and (now - self.pending_t) <= 120:
                    self.turning = 1
                    self.turn_dir = self.pending_dir
                    self.turn_start_time = now
                    self.turn_timed = 0
                    self.turn_max = self.TURN_TIME
                    self.turn_min_cur = self.TURN_MIN
                    self.turn_fast_cur = self.TURN_FAST
                    self.turn_slow_cur = self.TURN_SLOW
                    if self.hex_loop_force_right and self.hex.phase == HexState.LOOP:
                        self.turn_dir = +1
                    self.pending_dir = 0
                    self.corner_ok = 0
                    self.events.append((now, "CORNER %+d confirm" % self.turn_dir))
                elif (now - self.pending_t) > 120:
                    self.pending_dir = 0
            elif can_arm2 and (lt or rt) and s[2] == 0:
                self.pending_dir = +1 if (rt and not lt) else (-1 if (lt and not rt) else 0)
                self.pending_t = now
        else:
            if can_arm and (lt or rt):
                self.turning = 1
                self.turn_start_time = now
                self.turn_timed = 0
                self.turn_max = self.TURN_TIME
                self.turn_min_cur = self.TURN_MIN
                self.turn_fast_cur = self.TURN_FAST
                self.turn_slow_cur = self.TURN_SLOW
                if lt and not rt:
                    self.turn_dir = -1
                elif rt and not lt:
                    self.turn_dir = +1
                if self.hex_loop_force_right and self.hex.phase == HexState.LOOP:
                    self.turn_dir = +1
                self.corner_ok = 0
                self.events.append((now, "CORNER %+d" % self.turn_dir))
        # 中心线稳定计数（先判后更新）
        lt2 = (s[0] == 0 and s[1] == 0)
        rt2 = (s[3] == 0 and s[4] == 0)
        if self.stable_not_junction:
            if not (lt2 or rt2 or wide_black):
                self.corner_ok = min(self.corner_ok + 1, 100)
            else:
                self.corner_ok = 0
        elif s[2] == 0 and not lt2 and not rt2 and not wide_black:
            self.stable_bad = 0
            self.corner_ok = min(self.corner_ok + 1, 100)
        else:
            self.stable_bad += 1
            if self.stable_bad_tol == 0 or self.stable_bad >= self.stable_bad_tol:
                self.corner_ok = 0
        if wide_black and not self.in_black:
            self.in_black = 1
            if (not self.sym_arm) or (s[0] == 0 and s[4] == 0):
                self.black_episodes += 1
                if self.black_episodes >= 3:
                    self.finish_armed = 1      # 备份武装（sym_arm=1 时只认对称宽黑）
                self.events.append((now, "WIDE %d" % self.black_episodes))
            else:
                self.events.append((now, "WIDE_ASYM"))
        elif not wide_black:
            self.in_black = 0
        if self.finish_white > 0 and ((self.finish_armed and self.white_cnt >= self.finish_white) or self.white_cnt >= 300):
            self.state = 4
            self.events.append((now, "FINISH_STOP"))
        elif self.finish_white == 0 and wide_black and self.black_episodes >= 5:
            self.state = 4
        elif self.turning:
            self.state = 3
        elif lost_line:
            self.state = 0
        elif wide_black:
            self.state = 1
        elif (not self.no_turn_state) and (self.error >= 1.5 or self.error <= -1.5):
            self.state = 2
        else:
            self.started = 1
            self.state = 1
        if self.error < 3.0:
            self.last_error = self.error
            if self.error <= -1.5:
                self.last_dir = -1
            elif self.error >= 1.5:
                self.last_dir = +1
            else:
                self.last_dir = 0
        if self.state == 1:
            d_term = int(self.Kd * self.derivative)
            if abs(d_term) > 300:
                self.d_sat += 1
            self.steer = int(self.Kp * self.error) + d_term
            self.set_motor(self.BASE_SPEED - self.MOTOR_BIAS + self.steer,
                           self.BASE_SPEED + self.MOTOR_BIAS - self.steer)
        elif self.state == 0:
            if self.last_dir < 0:
                self.set_motor(self.TURN_SLOW, self.TURN_FAST)
            elif self.last_dir > 0:
                self.set_motor(self.TURN_FAST, self.TURN_SLOW)
            else:
                self.set_motor(self.BASE_SPEED - self.MOTOR_BIAS, self.BASE_SPEED + self.MOTOR_BIAS)
        elif self.state == 2:
            mag = abs(self.error)
            extra = 0
            if mag > 1.5:
                extra = int((mag - 1.5) * self.TURN_BOOST_K)
                extra = min(extra, self.TURN_BOOST)
                if self.error < 0:
                    extra = -extra
            d_term = int(self.Kd * self.derivative)
            if abs(d_term) > 300:
                self.d_sat += 1
            self.steer = int(self.Kp * self.error) + d_term + extra
            self.set_motor(self.low_speed - self.MOTOR_BIAS + self.steer,
                           self.low_speed + self.MOTOR_BIAS - self.steer)
        elif self.state == 3:
            elapsed = now - self.turn_start_time
            centered = (s[2] == 0)
            left_ok = not (s[0] == 0 and s[1] == 0)
            right_ok = not (s[3] == 0 and s[4] == 0)
            line_back = centered and left_ok and right_ok and not wide_black
            fast = self.turn_fast_cur
            slow = self.turn_slow_cur
            if ((not self.turn_timed and elapsed >= self.turn_min_cur and line_back) or elapsed >= self.turn_max):
                self.last_error = 0.0
                self.derivative = 0.0
                self.turning = 0
                self.turn_timed = 0
                self.turn_max = self.TURN_TIME
                self.corner_cool_until = now + self.corner_cool_ms
                self.corner_ok = 0
                self.events.append((now, "TURN_END"))
            elif self.turn_dir > 0:
                self.set_motor(fast, slow)
            else:
                self.set_motor(slow, fast)
        elif self.state == 4:
            self.turning = 0
            self.pwm_l = self.pwm_r = 0
            self.finish = 1
        return self.pwm_l, self.pwm_r


class Car:
    def __init__(self, x, y, h, kv, wheelbase, dead, gain_l=1.0, gain_r=1.0):
        self.x, self.y, self.h = x, y, h
        self.kv = kv
        self.L = wheelbase
        self.dead = dead
        self.gain_l = gain_l
        self.gain_r = gain_r

    def ws(self, pwm, gain):
        return 0.0 if pwm <= self.dead else (pwm - self.dead) * self.kv * gain

    def step(self, pl, pr, dt):
        vl, vr = self.ws(pl, self.gain_l), self.ws(pr, self.gain_r)
        v = 0.5 * (vl + vr)
        w = (vl - vr) / self.L
        self.h += w * dt
        self.x += v * math.cos(self.h) * dt
        self.y += v * math.sin(self.h) * dt


def project_all(x, y):
    """返回所有候选 (距离, 弧长)"""
    out = []
    for i in range(len(MAIN) - 1):
        x1, y1 = MAIN[i]
        x2, y2 = MAIN[i + 1]
        dx, dy = x2 - x1, y2 - y1
        l2 = dx * dx + dy * dy
        if l2 == 0:
            continue
        t = ((x - x1) * dx + (y - y1) * dy) / l2
        t = max(0.0, min(1.0, t))
        px, py = x1 + t * dx, y1 + t * dy
        out.append((math.hypot(x - px, y - py), ARC[i] + t * math.sqrt(l2)))
    return out


def run(kv, wheelbase, maxtime, kp, kd, d_clamp, gain_l=1.0, gain_r=0.875, noise=0.0, seed=1,
        base_speed=300, low_speed=150, turn_boost=150, turn_boost_k=240, no_turn_state=False,
        start=(2300.0, 610.0, 0.0), corner_cool_ms=0.0, corner_stable=0,
        turn_fast=None, turn_slow=None, finish_white=0, force_armed=0, sym_arm=0, stable_ignore_white=0,
        stable_not_junction=0, corner_need_frames=0, stable_bad_tol=0,
        hex_entry_min=0, hex_entry_fast=0, hex_entry_slow=0, hex_loop_force_right=0, corner_confirm=0,
        no_far_gate=1):
    ctrl = Controller(kp, kd, d_clamp, base_speed, low_speed, turn_boost, turn_boost_k, no_turn_state,
                      )
    ctrl.corner_cool_ms = corner_cool_ms
    ctrl.corner_stable = corner_stable
    if turn_fast is not None: ctrl.TURN_FAST = turn_fast
    if turn_slow is not None: ctrl.TURN_SLOW = turn_slow
    ctrl.finish_white = finish_white
    if force_armed: ctrl.finish_armed = 1
    ctrl.sym_arm = sym_arm
    ctrl.stable_ignore_white = stable_ignore_white
    ctrl.stable_not_junction = stable_not_junction
    ctrl.corner_need_frames = corner_need_frames
    ctrl.stable_bad_tol = stable_bad_tol
    ctrl.hex_entry_min = hex_entry_min
    ctrl.hex_entry_fast = hex_entry_fast
    ctrl.hex_entry_slow = hex_entry_slow
    ctrl.hex_loop_force_right = hex_loop_force_right
    ctrl.corner_confirm = corner_confirm
    ctrl.no_far_gate = no_far_gate
    car = Car(start[0], start[1], start[2], kv, wheelbase, ctrl.DEAD_PWM, gain_l, gain_r)
    cur_prog = 0.0
    t = 0.0
    now = 0
    steps = int(maxtime / 0.01)
    rec = {k: [] for k in ("t", "x", "y", "h", "state", "hex", "err", "d", "pwm_l", "pwm_r", "mask", "td", "prog")}
    events = []
    nev = 0
    lost_frames = 0
    off_frames = 0
    max_td = 0.0
    max_prog = 0.0
    deriv_hist = []
    for _ in range(steps):
        s = read_sensor(car.x, car.y, car.h)
        if noise > 0.0:
            seed = (seed * 1103515245 + 12345) & 0x7FFFFFFF
            if (seed >> 16) % 100 < noise * 100:
                i = (seed >> 8) % 5
                s[i] = 1 - s[i]
        mask = sum(1 << i for i in range(5) if s[i] == 0)
        pl, pr = ctrl.step(s, now)
        td = track_dist(car.x, car.y)
        # 连续弧长：在“离上一步不超过 400mm”的候选里取最近
        cands = [c for c in project_all(car.x, car.y) if abs(c[1] - cur_prog) < 400.0]
        prog = min(cands, key=lambda c: c[0])[1] if cands else cur_prog
        max_td = max(max_td, td)
        max_prog = max(max_prog, prog)
        if ctrl.white_cnt > 25:
            lost_frames += 1
        if td > 60:
            off_frames += 1
        rec["t"].append(t); rec["x"].append(car.x); rec["y"].append(car.y); rec["h"].append(car.h)
        rec["state"].append(ctrl.state); rec["hex"].append(ctrl.hex.phase)
        rec["err"].append(ctrl.error); rec["d"].append(ctrl.derivative)
        rec["pwm_l"].append(pl); rec["pwm_r"].append(pr); rec["mask"].append(mask)
        rec["td"].append(td); rec["prog"].append(prog)
        cur_prog = prog
        deriv_hist.append(abs(int(kd * ctrl.derivative)))
        if len(ctrl.events) > nev:
            for e in ctrl.events[nev:]:
                events.append((e[0] / 1000.0, e[1], car.x, car.y, td))
            nev = len(ctrl.events)
        for _ in range(10):
            car.step(pl, pr, 0.001)
        now += 10
        t += 0.01
        if ctrl.finish:
            break
        if td > 500 and ctrl.white_cnt > 60:
            events.append((t, "LEFT_TRACK", car.x, car.y, td))
            break
    return ctrl, car, rec, events, max_td, max_prog, t, lost_frames, off_frames, deriv_hist


def render(rec, path):
    from PIL import Image, ImageDraw, ImageFont
    X0, Y0, X1, Y1 = 550.0, 450.0, 3750.0, 2900.0
    S = 0.62
    W, H = int((X1 - X0) * S), int((Y1 - Y0) * S)
    img = Image.new("RGB", (W, H), (255, 255, 255))
    dr = ImageDraw.Draw(img)

    def P(x, y):
        return ((x - X0) * S, (y - Y0) * S)

    for s in TAPE:
        dr.line([P(s[0], s[1]), P(s[2], s[3])], fill=(0, 0, 0), width=6)
    colors = {0: (220, 40, 40), 1: (0, 150, 0), 2: (240, 140, 0), 3: (30, 90, 220), 4: (0, 0, 0)}
    last = None
    for i in range(len(rec["t"])):
        p = P(rec["x"][i], rec["y"][i])
        st = rec["state"][i]
        if last is not None and (i % 1 == 0):
            dr.line([last, p], fill=colors.get(st, (120, 120, 120)), width=2)
        last = p
    # 起点
    sx, sy = P(2300, 610)
    dr.ellipse([sx - 6, sy - 6, sx + 6, sy + 6], fill=(255, 0, 255))
    # 六边形切点
    for (hx, hy) in ((1598, 610), (1332, 2590)):
        px, py = P(hx, hy)
        dr.ellipse([px - 5, py - 5, px + 5, py + 5], outline=(255, 0, 0), width=2)
    try:
        font = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 16)
    except Exception:
        font = None
    dr.text((8, 8), "trajectory: green=LINE_FOLLOW orange=TURN blue=Right_Turn red=LOST_LINE", fill=(0, 0, 0), font=font)
    img.save(path)


def report(tag, outdir, ctrl, car, rec, events, max_td, max_prog, t, lost, off, dhist):
    lines = []
    lines.append("### %s" % tag)
    lines.append("仿真时长 %.2fs  最终状态=%d  FINISH=%d  黑区计数=%d" % (t, ctrl.state, ctrl.finish, ctrl.black_episodes))
    lines.append("最终位置 (%.0f, %.0f) 朝向 %.0f°  最大离线距离 %.1f mm  离线帧(td>60mm) %d  丢线帧 %d" %
                 (car.x, car.y, math.degrees(car.h), max_td, off, lost))
    lines.append("主线进度 %.0f / %.0f mm (%.1f%%)" % (max_prog, ROUTE_LEN, 100.0 * max_prog / ROUTE_LEN))
    hex_ent = [e for e in events if e[1].startswith("HEX_ENTER")]
    hex_exit = [e for e in events if e[1].startswith("HEX_EXIT")]
    fin_prog = rec["prog"][-1] if rec["prog"] else 0.0
    fin_pos = (rec["x"][-1], rec["y"][-1]) if rec["x"] else (0, 0)
    real_fin = ctrl.finish and fin_prog > 0.9 * ROUTE_LEN and math.hypot(fin_pos[0] - 2180, fin_pos[1] - 610) < 120
    lines.append("FINISH 位置(%.0f,%.0f) 进度%.1f%% -> %s" %
                 (fin_pos[0], fin_pos[1], 100.0 * fin_prog / ROUTE_LEN,
                  "真终点" if real_fin else ("假终点(中途宽黑计数到5)" if ctrl.finish else "未停车")))
    lines.append("HEX_ENTER %d 次, HEX_EXIT %d 次" % (len(hex_ent), len(hex_exit)))
    for e in hex_ent:
        dA = math.hypot(e[2] - 1598.0, e[3] - 610.0)
        dB = math.hypot(e[2] - 1332.0, e[3] - 2590.0)
        lines.append("   ENTER @%.2fs pos(%.0f,%.0f) 距A切点%.0fmm 距B切点%.0fmm" % (e[0], e[2], e[3], dA, dB))
    lines.append("大差速帧 (|Kd*d|>300): %d / %d (%.0f%%)" % (sum(1 for v in dhist if v > 300), len(dhist),
                                                         100.0 * sum(1 for v in dhist if v > 300) / max(1, len(dhist))))
    lines.append("事件（前 60 条，已过滤 TURN_END）：")
    cnt = 0
    for e in events:
        if e[1].startswith("TURN_END"):
            continue
        lines.append("  %6.2fs %-16s pos(%5.0f,%5.0f) td=%5.1f" % (e[0], e[1], e[2], e[3], e[4]))
        cnt += 1
        if cnt >= 60:
            lines.append("  ...")
            break
    txt = "\n".join(lines)
    with open(os.path.join(outdir, "report_%s.txt" % tag), "w", encoding="utf-8") as f:
        f.write(txt + "\n")
    return txt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kv", type=float, default=1.0)
    ap.add_argument("--wheelbase", type=float, default=110.0)
    ap.add_argument("--maxtime", type=float, default=120.0)
    ap.add_argument("--kp", type=float, default=25)
    ap.add_argument("--kd", type=float, default=1800)
    ap.add_argument("--dclamp", type=float, default=0.0)
    ap.add_argument("--tag", type=str, default="run")
    ap.add_argument("--outdir", type=str, default=".")
    ap.add_argument("--render", action="store_true")
    ap.add_argument("--sx", type=float, default=None)
    ap.add_argument("--sy", type=float, default=None)
    ap.add_argument("--sh", type=float, default=0.0)
    args = ap.parse_args()
    os.makedirs(args.outdir, exist_ok=True)
    start = (2300.0, 610.0, 0.0)
    if args.sx is not None and args.sy is not None:
        start = (args.sx, args.sy, math.radians(args.sh))
    ctrl, car, rec, events, max_td, max_prog, t, lost, off, dhist = run(
        args.kv, args.wheelbase, args.maxtime, args.kp, args.kd, args.dclamp, start=start)
    txt = report(args.tag, args.outdir, ctrl, car, rec, events, max_td, max_prog, t, lost, off, dhist)
    print(txt)
    if args.render:
        render(rec, os.path.join(args.outdir, "traj_%s.png" % args.tag))


if __name__ == "__main__":
    main()