import math
import car_sim as S


def run(start=(1450.0, 610.0, 0.0), mt=14.0, **ov):
    kw = dict(base=300, lw=10.0, pre_to=600, entry_min=260, entry_max=330,
              entry_fast=420, entry_slow=140, vmin=520, vmax=600,
              vfast=420, vslow=140, block=1, hold=1, ahead=0.0)
    kw.update(ov)
    return S.run(1.0, 110.0, mt, 150, 800, 0.2, gain_l=1.0, gain_r=0.875,
                 base_speed=kw['base'], low_speed=150, turn_boost=150,
                 turn_boost_k=240, start=start, corner_cool_ms=250.0,
                 corner_stable=2, finish_white=15, sym_arm=1,
                 corner_need_frames=2, stable_bad_tol=8,
                 hex_entry_min=kw['entry_min'], hex_entry_max=kw['entry_max'],
                 hex_entry_fast=kw['entry_fast'], hex_entry_slow=kw['entry_slow'],
                 hex_loop_force_right=1, no_far_gate=0, lw_half=kw['lw'],
                 block_hex_junction=kw['block'], hold_hex_straight=kw['hold'],
                 hex_vertex_min=kw['vmin'], hex_vertex_max=kw['vmax'],
                 hex_vertex_fast=kw['vfast'], hex_vertex_slow=kw['vslow'],
                 hex_pre_timeout=kw['pre_to'], sensor_ahead=kw['ahead'])


def show(tag, res):
    ctrl, car, rec, events, max_td, max_prog, t, lost, off, dh = res
    ent = [e for e in events if e[1] == 'HEX_ENTER']
    ex = [e for e in events if e[1] == 'HEX_EXIT']
    cor = [e for e in events if e[1].startswith('CORNER')]
    print('%-30s t=%5.2f fin=%d pos=(%4.0f,%4.0f) off=%5.1f lost=%3d phase=%d HEX=%d/%d COR=%d' %
          (tag, t, ctrl.finish, car.x, car.y, max_td, lost, ctrl.hex.phase,
           len(ent), len(ex), len(cor)))
    if ent:
        print('    enter %.2fs (%.0f,%.0f)' % (ent[0][0], ent[0][2], ent[0][3]))
    if cor:
        print('    corners:', [(round(e[0], 2), e[1], round(e[2]), round(e[3])) for e in cor[:8]])


print('=== entry turn duration (edge is +30 deg; 420/140 ~= 115 deg/s) ===')
for emin, emax in ((200, 240), (240, 280), (260, 300), (280, 320), (300, 360), (320, 380)):
    show('entry %d..%dms' % (emin, emax), run(entry_min=emin, entry_max=emax))

print()
print('=== entry at low speed with PRE timeout 600ms ===')
for sp in (150, 200, 250, 300):
    show('speed %d' % sp, run(base=sp, mt=20.0))

print()
print('=== full hexagon loop attempt (entry 260ms, vertex 60deg) ===')
for a in (0.0, 30.0, 50.0, 70.0):
    show('hex loop ahead=%.0f' % a, run(mt=25.0, ahead=a))
