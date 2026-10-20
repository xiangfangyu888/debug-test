import math
import car_sim as S


def run(a, fast=500, slow=0, tmax=600, mt=6.0, lw=10.0):
    return S.run(1.0, 110.0, mt, 150, 800, 0.2, gain_l=1.0, gain_r=0.875,
                 base_speed=300, low_speed=150, turn_boost=150, turn_boost_k=240,
                 start=(2400.0, 1210.0, math.pi), corner_cool_ms=250.0,
                 corner_stable=2, corner_need_frames=2, stable_bad_tol=8,
                 no_far_gate=0, lw_half=lw, turn_fast=fast, turn_slow=slow,
                 turn_time=tmax, sensor_ahead=a)


def show(tag, res):
    ctrl, car, rec, events, max_td, max_prog, t, lost, off, dh = res
    ce = [e for e in events if e[1].startswith('CORNER')]
    te = [e for e in events if e[1] == 'TURN_END']
    htxt = ''
    if te:
        i = min(len(rec['h']) - 1, int(round(te[0][0] / 0.01)))
        htxt = 'head=%.0fdeg' % (math.degrees(rec['h'][i]) % 360)
    dur = '%.0fms' % (1000 * (te[0][0] - ce[0][0])) if (ce and te) else '-'
    print('%-24s t=%4.1fs off=%5.1f lost=%3d COR=%d turn=%s %s end=(%.0f,%.0f) fin=%d' %
          (tag, t, max_td, lost, len(ce), dur, htxt, car.x, car.y, ctrl.finish))


print('=== 90deg corner: sensor bar ahead of axle ===')
for a in (0, 30, 50, 70, 90, 110):
    show('ahead=%dmm pivot' % a, run(a))
print()
print('=== 90deg corner: sensor ahead + slower turn 350/50, T=700 ===')
for a in (0, 30, 50, 70, 90, 110):
    show('ahead=%dmm 350/50' % a, run(a, fast=350, slow=50, tmax=700))
