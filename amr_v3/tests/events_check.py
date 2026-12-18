"""Check dynamic truth, sweeps and event transitions independent of the comparison samples."""
from events import Truth,conflict,E
from simulation import World,Leg,loop
from planning import Plan
import numpy as np
def straight(w):
    """Simple integration fixture only. m,m,rad."""
    p=np.linspace(w.start,w.goal,220)
    low,d,_=w.geometry.path_gap(p)
    assert low>.10
    return Leg(w,Plan(p,p,dict(plan_success=True,raw_clearance_lower_m=low,raw_clearance_sampled_m=d),{}),'S0')
for name in ['M6','Door','Crowd']:
    w=World(name)
    for seed in range(401,431):
        t=Truth(w,seed,'door_valid' if name=='Door' else 'reactive')
        if name=='Door':
            assert t.confirmation(t.open_s-1.)==(True,True,False)
            assert t.confirmation(t.open_s+1.)==(True,True,True)
            assert t.geometry(t.open_s-1.).gap([7.5,5,0])==0
            assert t.geometry(t.open_s+1.).gap([7.5,5,0])>.1
        for ts in np.arange(0,50,.1):
            for x,y,r,vx,vy in t.actors(ts):
                a,b,c,d=w.rects.T
                assert np.hypot(np.maximum(0,np.maximum(a-x,x-c)),np.maximum(0,np.maximum(b-y,y-d))).min()>=r-1e-9
for name,scenario in [('M6','yield'),('M6','reactive'),('Door','door_valid'),('Door','door_stale'),('Door','door_timeout')]:
    w=World(name);legs=[straight(w)] if name=='M6' else [straight(World(name,i)) for i in (2,3)]
    truth=Truth(w,9801,scenario)
    tr,r,ev=loop(w,legs,truth,None,'PID_MPC','shared','corrected_delta',{},9801,{'lag'})
    print(name,scenario,r['success'],r['failure_reason'],r['yield_s'],r['door_wait_s'],r['monitor_count'],ev)
    if scenario=='door_valid':
        assert r['success'] and r['door_switch_s']>=truth.open_s+truth.lag+0.0999
    if scenario in ('door_stale','door_timeout'):
        assert not r['success'] and r['failure_reason']=='door_timeout' and not r['replan_count']
    if scenario=='yield':assert r['success'] and r['yield_s']>0
print('Events verified')
