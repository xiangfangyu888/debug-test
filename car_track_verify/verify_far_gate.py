import math
import car_sim as S

def sim(start, mt, gate):
    return S.run(1.0, 110.0, mt, 25, 1800, 0.05, gain_l=1.0, gain_r=0.875,
                 base_speed=300, low_speed=150, turn_boost=150, turn_boost_k=240,
                 start=start, corner_cool_ms=250.0, corner_stable=2,
                 finish_white=15, sym_arm=1,
                 stable_not_junction=0, corner_need_frames=2, stable_bad_tol=8,
                 hex_entry_min=160, hex_entry_fast=420, hex_entry_slow=140,
                 hex_loop_force_right=1, no_far_gate=gate)

def show(name, start, mt):
    for gate in (0, 1):
        ctrl, car, rec, events, max_td, max_prog, t, lost, off, dh = sim(start, mt, gate)
        cs = [e for e in events if e[1].startswith("CORNER")]
        print("%-16s 远探头门=%-2s t=%5.1fs 终点=(%5.0f,%5.0f) 最大离线=%5.1f CORNER=%d %s" %
              (name, "开" if gate else "关", t, car.x, car.y, max_td, len(cs),
               [(round(e[0],1), round(e[2])) for e in cs][:5]))
    print()

show("十字", (2800.0, 1210.0, math.pi), 10.0)
show("90°直角弯", (2400.0, 1210.0, math.pi), 12.0)
show("整圈", (2300.0, 610.0, 0.0), 120.0)