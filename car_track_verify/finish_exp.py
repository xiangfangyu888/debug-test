import math
import car_sim as S

def trial(fw, force):
    ctrl, car, rec, events, max_td, max_prog, t, lost, off, dh = S.run(
        1.0, 110.0, 15.0, 25, 1800, 0.0, gain_l=1.0, gain_r=0.875,
        start=(1900.0, 610.0, 0.0), finish_white=fw, force_armed=force)
    stopped = (ctrl.pwm_l == 0 and ctrl.pwm_r == 0)
    return car, stopped, [e for e in events if "FINISH" in e[1]], t

for name, fw, force in (("原逻辑（数黑区>=5）", 0, 0), ("新逻辑（武装后全白150ms）", 15, 1)):
    car, stopped, evs, t = trial(fw, force)
    print("%-26s: t=%5.1fs 终点=(%.0f,%.0f) 停车=%s %s" %
          (name, t, car.x, car.y, "是" if stopped else "否", evs[:3]))
print()
print("说明：起点 (1900,610) 向东 280mm 后是 120mm 终点缺口(2180~2300)，")
print("      旧逻辑靠 black_episodes>=5，本图一圈只有 3 个宽黑区，永远不会停；")
print("      新逻辑武装后全白 15 帧即停，应停在缺口内 (2180<x<2300)。")
