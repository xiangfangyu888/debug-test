import math
import car_sim as S

BASE = dict(kv=1.0, L=110.0, kp=150, kd=800, dclamp=0.2,
            base=300, low=150, boost=150, boostk=240,
            cool=250.0, stable=2, finish_white=15, sym_arm=1,
            corner_need_frames=2, stable_bad_tol=8,
            hex_entry_min=160, hex_entry_fast=420, hex_entry_slow=140,
            hex_loop_force_right=1, no_far_gate=0)

def run(name, start, mt, **ov):
    kw = dict(BASE); kw.update(ov)
    ctrl, car, rec, events, max_td, max_prog, t, lost, off, dh = S.run(
        kw['kv'], kw['L'], mt, kw['kp'], kw['kd'], kw['dclamp'],
        gain_l=1.0, gain_r=0.875, base_speed=kw['base'], low_speed=kw['low'],
        turn_boost=kw['boost'], turn_boost_k=kw['boostk'], start=start,
        corner_cool_ms=kw['cool'], corner_stable=kw['stable'],
        finish_white=kw['finish_white'], sym_arm=kw['sym_arm'],
        corner_need_frames=kw['corner_need_frames'], stable_bad_tol=kw['stable_bad_tol'],
        hex_entry_min=kw['hex_entry_min'], hex_entry_fast=kw['hex_entry_fast'],
        hex_entry_slow=kw['hex_entry_slow'], hex_loop_force_right=kw['hex_loop_force_right'],
        no_far_gate=kw['no_far_gate'])
    print('=== %s ===' % name)
    print('t=%.2fs finish=%d pos=(%.0f,%.0f) heading=%.0f max_off=%.1f lost=%d hexphase=%d' %
          (t, ctrl.finish, car.x, car.y, math.degrees(car.h) % 360, max_td, lost, ctrl.hex.phase))
    print('max_progress=%.1f%%  HEX_ENTER=%d HEX_EXIT=%d' %
          (100.0*max_prog/S.ROUTE_LEN,
           sum(1 for e in events if e[1]=='HEX_ENTER'),
           sum(1 for e in events if e[1]=='HEX_EXIT')))
    print('events:', [(round(e[0],2), e[1], round(e[2]), round(e[3])) for e in events
                      if e[1] in ('FINISH_STOP',) or e[1].startswith(('CORNER','WIDE','HEX','TURN_END'))][:20])
    return ctrl, car, rec, events

run('整圈', (2300.0,610.0,0.0), 60.0)
run('90°直角弯', (2400.0,1210.0,math.pi), 15.0)
run('六边形A', (1450.0,610.0,0.0), 20.0)
run('六边形A-从900', (900.0,610.0,0.0), 30.0)
run('六边形B-西行', (1900.0,2590.0,math.pi), 30.0)
