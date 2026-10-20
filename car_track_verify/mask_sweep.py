import math
import car_sim as S


def sweep(tag, half, yoff=0.0, yaw=0.0):
    print('--- %s half=%.0f yoff=%.0f yaw=%.1f ---' % (tag, half, yoff, yaw))
    prev = None
    for x in range(1450, 1760):
        raw = S.read_sensor(x, 610.0 + yoff, math.radians(yaw), half)
        m = sum(1 << i for i in range(5) if raw[i] == 0)
        if m != prev:
            print('  x=%4d d=%+4d mask=%02X' % (x, x - 1598, m))
            prev = m


for h in (9.0, 10.0, 11.0, 12.0):
    sweep('A east', h)
sweep('A east offset +8mm', 11.0, yoff=8.0)
sweep('A east offset -8mm', 11.0, yoff=-8.0)
sweep('A east yaw +4deg', 11.0, yaw=4.0)
sweep('A east yaw -4deg', 11.0, yaw=-4.0)
