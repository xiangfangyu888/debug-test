import math
import car_sim as S

LOG = []
class LC(S.Controller):
    def step(self, s, now):
        r = super().step(s, now)
        m = sum(1 << i for i in range(5) if s[i] == 0)
        LOG.append((now/1000.0, m, self.error, self.state, self.turning, self.corner_junc_cnt,
                    self.junc_far, self.corner_ok))
        return r

def trial(yaw_deg, label):
    LOG.clear()
    orig = S.Controller
    S.Controller = LC
    try:
        ctrl, car, rec, events, mtd, mp, t, lost, off, dh = S.run(
            1.0, 110.0, 4.0, 150, 1500, 0.2, gain_l=1.0, gain_r=0.875,
            base_speed=300, low_speed=150, turn_boost=150, turn_boost_k=240,
            start=(2400.0, 1210.0, math.pi + math.radians(yaw_deg)),
            corner_cool_ms=250.0, corner_stable=2, finish_white=15,
            corner_need_frames=2, stable_bad_tol=8, no_far_gate=0,
            turn_fast=350, turn_slow=50, turn_time=700)
    finally:
        S.Controller = orig
    cs = [e for e in events if e[1].startswith("CORNER")]
    print("=== %s 偏航%+.0f°  事件: %s" % (label, yaw_deg, [(round(e[0],2),e[1]) for e in cs]))
    # 打印掩码变化（去重）
    prev = None
    for (tt,m,e,st,tu,jc,jf,ok) in LOG:
        if 0.3 <= tt <= 1.2 and (m != prev):
            print("   t=%5.2f mask=%02X err=%+5.2f state=%d turning=%d junc=%d junc_far=%d ok=%d" % (tt,m,e,st,tu,jc,jf,ok))
            prev = m

trial(0, "无偏航")
trial(3, "右偏3度")
trial(-3, "左偏3度")
