import math
import car_sim as S


def run(mt=120.0, **ov):
    kw = dict(kp=150, kd=800, dclamp=0.2, base=300, lw=10.0, ahead=30.0,
              tf=350, ts=50, tmax=700, entry_min=260, entry_max=320,
              entry_fast=420, entry_slow=140, vmin=520, vmax=620,
              vfast=420, vslow=140, pre_to=800)
    kw.update(ov)
    return S.run(1.0, 110.0, mt, kw['kp'], kw['kd'], kw['dclamp'],
                 gain_l=1.0, gain_r=0.875, base_speed=kw['base'],
                 low_speed=150, turn_boost=150, turn_boost_k=240,
                 start=(2300.0, 610.0, 0.0), corner_cool_ms=250.0,
                 corner_stable=2, finish_white=15, sym_arm=1, backup_arm=0,
                 corner_need_frames=2, stable_bad_tol=8,
                 hex_entry_min=kw['entry_min'], hex_entry_max=kw['entry_max'],
                 hex_entry_fast=kw['entry_fast'], hex_entry_slow=kw['entry_slow'],
                 hex_loop_force_right=1, no_far_gate=0, lw_half=kw['lw'],
                 block_hex_junction=1, hold_hex_straight=1,
                 hex_vertex_min=kw['vmin'], hex_vertex_max=kw['vmax'],
                 hex_vertex_fast=kw['vfast'], hex_vertex_slow=kw['vslow'],
                 hex_pre_timeout=kw['pre_to'], sensor_ahead=kw['ahead'],
                 turn_fast=kw['tf'], turn_slow=kw['ts'], turn_time=kw['tmax'])


for ahead in (0.0, 30.0, 50.0):
    ctrl, car, rec, events, max_td, max_prog, t, lost, off, dh = run(ahead=ahead)
    print('=== full lap ahead=%.0f ===' % ahead)
    print('t=%.1fs finish=%d pos=(%.0f,%.0f) progress=%.1f%% off=%.1f lost=%d hex=%d/%d phase=%d' %
          (t, ctrl.finish, car.x, car.y, 100.0 * max_prog / S.ROUTE_LEN, max_td,
           lost, sum(1 for e in events if e[1] == 'HEX_ENTER'),
           sum(1 for e in events if e[1] == 'HEX_EXIT'), ctrl.hex.phase))
    print('events:', [(round(e[0], 2), e[1]) for e in events
                      if e[1].startswith(('HEX', 'CORNER', 'WIDE', 'FINISH'))][:40])
    print()
