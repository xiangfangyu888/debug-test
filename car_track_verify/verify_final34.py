import math
import car_sim as S

def sim(start, mt, force=0):
    return S.run(1.0, 110.0, mt, 25, 1800, 0.05, gain_l=1.0, gain_r=0.875,
                 base_speed=300, low_speed=150, turn_boost=150, turn_boost_k=240,
                 start=start, corner_cool_ms=250.0, corner_stable=2,
                 finish_white=15, sym_arm=1,
                 stable_not_junction=0, corner_need_frames=2, stable_bad_tol=8,
                 hex_entry_min=160, hex_entry_fast=420,
                 hex_entry_slow=140, hex_loop_force_right=1, force_armed=force)

def show(name, start, mt, **kw):
    ctrl, car, rec, events, max_td, max_prog, t, lost, off, dh = sim(start, mt, **kw)
    cs = [e for e in events if e[1].startswith("CORNER")]
    enters = [e for e in events if e[1] == "HEX_ENTER"]
    stop = "停车" if ctrl.finish else "未停"
    print("%-20s t=%5.1fs %s 终点=(%5.0f,%5.0f) 最大离线=%5.1f CORNER=%d HEX=%d" %
          (name, t, stop, car.x, car.y, max_td, len(cs), len(enters)))
    if cs: print("      corners:", [(round(e[0],1), e[1], round(e[2]), round(e[3])) for e in cs][:8])

print("== 最终配置（第 1~4 条全部生效）==")
show("整圈", (2300.0, 610.0, 0.0), 150.0)
show("90°直角弯", (2400.0, 1210.0, math.pi), 12.0)
show("六边形A", (900.0, 610.0, 0.0), 30.0)
show("十字", (2800.0, 1210.0, math.pi), 10.0)
show("发夹弯", (2900.0, 610.0, 0.0), 20.0)
show("终点缺口(强制武装)", (1900.0, 610.0, 0.0), 10.0, force=1)