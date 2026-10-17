import math
import car_sim as S
LOG=[]
class LC(S.Controller):
    def step(self,s,now):
        r=super().step(s,now)
        m=sum(1<<i for i in range(5) if s[i]==0)
        LOG.append((now/1000.0,m,self.turning,self.turn_min_cur,self.turn_fast_cur,self.turn_slow_cur,self.state))
        return r
S.Controller=LC
def run(entry):
    LOG.clear()
    return S.run(1.0,110.0,12.0,25,1800,0.05,gain_l=1.0,gain_r=0.875,
                 base_speed=300,low_speed=150,turn_boost=150,turn_boost_k=240,
                 start=(900.0,610.0,0.0),corner_cool_ms=250.0,corner_stable=2,
                 finish_white=15,sym_arm=1,stable_not_junction=0,
                 corner_need_frames=2,stable_bad_tol=8,
                 hex_entry_min=(160 if entry else 0),
                 hex_entry_fast=(420 if entry else 0),
                 hex_entry_slow=(140 if entry else 0),
                 hex_loop_force_right=1)
for entry in (False, True):
    ctrl,car,rec,events,mtd,mp,t,l,o,dh = run(entry)
    print("== 入口 160ms %s ==" % ("开" if entry else "关"))
    print("事件:", [(round(e[0],2), e[1], round(e[2]), round(e[3])) for e in events][:6])
    for (tt,m,tu,tmin,tf,ts,st) in LOG:
        if 2.35 <= tt <= 2.85 and int(round(tt*100)) % 5 == 0:
            print("t=%5.2f mask=%02X turning=%d min=%d fast=%d slow=%d" % (tt,m,tu,tmin,tf,ts))
    print()