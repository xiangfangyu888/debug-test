import math
import car_sim as S


def run(fast, slow, tmax, start=(2400.0, 1210.0, math.pi), mt=6.0, lw=11.0):
    return S.run(1.0, 110.0, mt, 150, 800, 0.2, gain_l=1.0, gain_r=0.875,
                 base_speed=300, low_speed=150, turn_boost=150, turn_boost_k=240,
                 start=start, corner_cool_ms=250.0, corner_stable=2,
                 corner_need_frames=2, stable_bad_tol=8, no_far_gate=0,
                 turn_fast=fast, turn_slow=slow, turn_time=tmax, lw_half=lw)


def show(tag, res):
    ctrl, car, rec, events, max_td, max_prog, t, lost, off, dh = res
    ce = [e for e in events if e[1].startswith('CORNER')]
    te = [e for e in events if e[1] == 'TURN_END']
    htxt = ''
    if te:
        i = min(len(rec['h']) - 1, int(round(te[0][0] / 0.01)))
        htxt = ' head=%.0fdeg' % (math.degrees(rec['h'][i]) % 360)
    dur = '%.0fms' % (1000 * (te[0][0] - ce[0][0])) if (ce and te) else '-'
    print('%-22s t=%4.1fs off=%5.1fmm lost=%3d COR=%d turn=%s%s end=(%.0f,%.0f) fin=%d' %
          (tag, t, max_td, lost, len(ce), dur, htxt, car.x, car.y, ctrl.finish))


print('=== 90deg corner: rolling vs pivot turn ===')
for fast, slow, tmax in ((500, 0, 600), (500, 200, 600), (500, 250, 600),
                         (450, 150, 600), (500, 200, 800), (500, 250, 800),
                         (450, 150, 800), (400, 100, 800), (350, 50, 800)):
    show('fast=%d slow=%d T=%d' % (fast, slow, tmax), run(fast, slow, tmax))

print()
print('=== same sweep, second corner and cross ===')
for fast, slow, tmax in ((500, 0, 600), (500, 200, 800), (450, 150, 800)):
    show('full6s fast=%d slow=%d' % (fast, slow), run(fast, slow, tmax, mt=14.0))
