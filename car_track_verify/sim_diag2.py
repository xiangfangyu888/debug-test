import math
import car_sim as S


BASE = dict(kv=1.0, L=110.0, kp=150, kd=800, dclamp=0.2,
            base=300, low=150, boost=150, boostk=240, finish_white=15,
            lw_half=9.0, block=0, hold=0, hex_min=160, hex_fast=420,
            hex_slow=140, loop_right=1)


def run(start, mt, **ov):
    kw = dict(BASE)
    kw.update(ov)
    return S.run(kw['kv'], kw['L'], mt, kw['kp'], kw['kd'], kw['dclamp'],
                 gain_l=1.0, gain_r=0.875, base_speed=kw['base'],
                 low_speed=kw['low'], turn_boost=kw['boost'],
                 turn_boost_k=kw['boostk'], start=start,
                 corner_cool_ms=250.0, corner_stable=2,
                 finish_white=kw['finish_white'], sym_arm=1,
                 corner_need_frames=2, stable_bad_tol=8,
                 hex_entry_min=kw['hex_min'], hex_entry_fast=kw['hex_fast'],
                 hex_entry_slow=kw['hex_slow'], hex_loop_force_right=kw['loop_right'],
                 no_far_gate=0, lw_half=kw['lw_half'],
                 block_hex_junction=kw['block'], hold_hex_straight=kw['hold'])


def summary(tag, res):
    ctrl, car, rec, events, max_td, max_prog, t, lost, off, dh = res
    enters = [e for e in events if e[1] == 'HEX_ENTER']
    exits = [e for e in events if e[1] == 'HEX_EXIT']
    corners = [e for e in events if e[1].startswith('CORNER')]
    ends = [e for e in events if e[1] == 'TURN_END']
    print('%-34s t=%5.2f finish=%d pos=(%4.0f,%4.0f) off=%5.1f lost=%3d HEX=%d/%d CORNER=%d' %
          (tag, t, ctrl.finish, car.x, car.y, max_td, lost, len(enters), len(exits), len(corners)))
    if enters:
        for e in enters:
            dA = math.hypot(e[2] - 1598.0, e[3] - 610.0)
            dB = math.hypot(e[2] - 1332.0, e[3] - 2590.0)
            print('    ENTER %.2fs pos(%.0f,%.0f) dA=%.0f dB=%.0f' % (e[0], e[2], e[3], dA, dB))
    if corners and ends:
        print('    corner %.2fs -> turn_end %.2fs (%.0fms) at (%.0f,%.0f)' %
              (corners[0][0], ends[0][0], 1000 * (ends[0][0] - corners[0][0]), ends[0][2], ends[0][3]))
    return ctrl, car, rec, events


print('=== 90 degree right corner: effect of sensor spot width (lw_half) ===')
for lh in (9.0, 10.0, 11.0, 12.0):
    summary('corner lw_half=%.0f' % lh, run((2400.0, 1210.0, math.pi), 6.0, lw_half=lh))

print()
print('=== hexagon A: block corner / hold straight / sensor spot ===')
for block, hold in ((0, 0), (1, 0), (1, 1)):
    for lh in (9.0, 11.0, 12.0):
        summary('hex blk=%d hold=%d lw=%.0f' % (block, hold, lh),
                run((1450.0, 610.0, 0.0), 12.0, block=block, hold=hold, lw_half=lh))

print()
print('=== hexagon A: speed sweep with block+hold (lw_half=11) ===')
for sp in (150, 200, 250, 300, 350, 400):
    summary('hex speed=%d' % sp, run((1450.0, 610.0, 0.0), 18.0, base=sp,
                                     block=1, hold=1, lw_half=11.0))

print()
print('=== hexagon A: entry turn length (block+hold, lw_half=11) ===')
for hmin, hfast, hslow in ((160, 420, 140), (350, 420, 140), (500, 420, 140), (380, 500, 0)):
    summary('hex min=%d fast=%d slow=%d' % (hmin, hfast, hslow),
            run((1450.0, 610.0, 0.0), 15.0, block=1, hold=1, lw_half=11.0,
                hex_min=hmin, hex_fast=hfast, hex_slow=hslow))
