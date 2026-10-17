import math
import car_sim as S

def trial(fast, slow, cool=250.0, stable=2):
    ctrl, car, rec, events, max_td, max_prog, t, lost, off, dh = S.run(
        1.0, 110.0, 12.0, 25, 1800, 0.0, gain_l=1.0, gain_r=0.875,
        start=(2400.0, 1210.0, math.pi), corner_cool_ms=cool, corner_stable=stable,
        turn_fast=fast, turn_slow=slow)
    corners = [e for e in events if e[1].startswith("CORNER")]
    hnorm = math.degrees(car.h) % 360.0
    # 成功标准：最终在 x≈2250 的竖直边上、y 明显减小、朝向≈北(270°)
    ok = (2200 < car.x < 2320 and car.y < 1150 and abs(((hnorm - 270 + 180) % 360) - 180) < 25)
    return car, corners, hnorm, ok, max_td, t

print("TURN_FAST/SLOW  corner次数  终点(x,y)  朝向(归一)  转90°成功  最大离线")
for fast, slow in ((500, 0), (450, 90), (400, 120), (350, 150), (300, 150), (300, 180)):
    car, corners, hn, ok, td, t = trial(fast, slow)
    print("%4d/%3d          %2d        (%4.0f,%4.0f)   %6.1f      %s        %5.1f" %
          (fast, slow, len(corners), car.x, car.y, hn, "是" if ok else "否", td))
