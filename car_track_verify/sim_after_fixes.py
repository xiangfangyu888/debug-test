import math
import car_sim as S

# 当前 main.c 的参数（与代码一一对应）
CFG = dict(kp=25, kd=1800, dclamp=0.05, base=300, low=150, boost=150, boostk=240,
           cool=250.0, stable=2, finish_white=15)
ROUTE = S.ROUTE_LEN

def run(start, maxtime, kv=1.0, L=110.0, gainr=0.875, tag="x", **ov):
    kw = dict(CFG); kw.update(ov)
    ctrl, car, rec, events, max_td, max_prog, t, lost, off, dh = S.run(
        kv, L, maxtime, kw["kp"], kw["kd"], kw["dclamp"], gain_l=1.0, gain_r=gainr,
        base_speed=kw["base"], low_speed=kw["low"], turn_boost=kw["boost"], turn_boost_k=kw["boostk"],
        start=start, corner_cool_ms=kw["cool"], corner_stable=kw["stable"],
        finish_white=kw["finish_white"])
    return ctrl, car, rec, events, max_td, max_prog, t, tag

def brief(name, ctrl, car, events, max_td, max_prog, t):
    key = [e for e in events if not e[1].startswith(("HEX",))]
    stops = "停车" if ctrl.finish else "未停"
    print("%-28s t=%5.1fs %s 终点=(%5.0f,%5.0f) 朝向=%6.1f 最大离线=%5.1fmm 进度=%5.1f%%" %
          (name, t, stops, car.x, car.y, math.degrees(car.h) % 360.0, max_td, 100.0 * max_prog / ROUTE))
    print("    事件:", [(round(e[0],1), e[1], round(e[2]), round(e[3])) for e in key][:10])

print("========== 1) 整圈（当前 main.c 参数，模型 L=110, KV=1.0）==========")
ctrl, car, rec, events, max_td, max_prog, t, _ = run((2300.0, 610.0, 0.0), 120.0, tag="lap")
brief("整圈", ctrl, car, events, max_td, max_prog, t)
import car_sim
car_sim.render(rec, "traj_after_fixes.png")

print()
print("========== 2) 整圈对模型参数的敏感性 ==========")
for name, kv, L, gainr in (("轮距 80mm", 1.0, 80.0, 0.875),
                           ("轮距 140mm", 1.0, 140.0, 0.875),
                           ("KV 0.8", 0.8, 110.0, 0.875),
                           ("右电机再弱 5%", 1.0, 110.0, 0.85)):
    ctrl, car, rec2, events2, max_td2, max_prog2, t2, _ = run((2300.0, 610.0, 0.0), 60.0, kv=kv, L=L, gainr=gainr, tag=name)
    brief(name, ctrl, car, events2, max_td2, max_prog2, t2)

print()
print("========== 3) 单元素场景 ==========")
scen = [
    ("发夹弯 R300 180°", (2900.0, 610.0, 0.0), 20.0),
    ("90° 直角弯",       (2400.0, 1210.0, math.pi), 15.0),
    ("六边形 A 入口",     (900.0, 610.0, 0.0), 30.0),
    ("十字 (2650,1210)", (2800.0, 1210.0, math.pi), 10.0),
    ("终点缺口",          (1900.0, 610.0, 0.0), 10.0),
]
for name, start, mt in scen:
    ctrl, car, rec3, events3, max_td3, max_prog3, t3, _ = run(start, mt, tag=name)
    key = [e for e in events3 if e[1] in ("FINISH_STOP",) or e[1].startswith(("CORNER","WIDE","HEX"))]
    print("%-24s t=%5.1fs 终点=(%5.0f,%5.0f) 最大离线=%6.1fmm 停车=%s 事件=%s" %
          (name, t3, car.x, car.y, max_td3, "是" if ctrl.finish else "否",
           [(round(e[0],1), e[1]) for e in key][:8]))