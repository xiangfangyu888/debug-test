import math
import car_sim as S

CFG = dict(kp=25, kd=1800, dclamp=0.05, base=300, low=150, boost=150, boostk=240,
           cool=250.0, stable=2, tol=8, far=1, finish_white=15)

def run(start, mt, kv=1.0, L=110.0, gainr=0.875):
    return S.run(kv, L, mt, CFG["kp"], CFG["kd"], CFG["dclamp"], gain_l=1.0, gain_r=gainr,
                 base_speed=CFG["base"], low_speed=CFG["low"], turn_boost=CFG["boost"],
                 turn_boost_k=CFG["boostk"], start=start, corner_cool_ms=CFG["cool"],
                 corner_stable=CFG["stable"], finish_white=CFG["finish_white"],
                 sym_arm=1, stable_not_junction=0, corner_need_frames=2,
                 stable_bad_tol=CFG["tol"], hex_entry_min=160, hex_entry_fast=420,
                 hex_entry_slow=140, hex_loop_force_right=1, no_far_gate=CFG["far"])

def brief(name, start, mt, **kw):
    ctrl, car, rec, events, max_td, max_prog, t, lost, off, dh = run(start, mt, **kw)
    cs = [e for e in events if e[1].startswith("CORNER")]
    he = [e for e in events if e[1] == "HEX_ENTER"]
    print("%-22s t=%5.1fs %-2s 终点=(%5.0f,%5.0f) 离线=%5.1fmm CORNER=%d HEX=%d" %
          (name, t, "停车" if ctrl.finish else "未停", car.x, car.y, max_td, len(cs), len(he)))

print("========== 最终仿真（当前 main.c 逻辑）==========")
brief("整圈 L=110 KV=1.0", (2300.0, 610.0, 0.0), 120.0)
print("--- 模型敏感性 ---")
brief("整圈 L=80", (2300.0, 610.0, 0.0), 60.0, L=80.0)
brief("整圈 L=140", (2300.0, 610.0, 0.0), 60.0, L=140.0)
brief("整圈 KV=0.8", (2300.0, 610.0, 0.0), 60.0, kv=0.8)
brief("整圈 右电机-5%", (2300.0, 610.0, 0.0), 60.0, gainr=0.85)
print("--- 单元素 ---")
brief("发夹弯", (2900.0, 610.0, 0.0), 20.0)
brief("90°直角弯", (2400.0, 1210.0, math.pi), 12.0)
brief("十字", (2800.0, 1210.0, math.pi), 10.0)
brief("六边形A", (900.0, 610.0, 0.0), 25.0)
brief("终点缺口", (1900.0, 610.0, 0.0), 10.0)
