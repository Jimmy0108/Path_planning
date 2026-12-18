"""Exploratory closed-loop tests on Test only. No holdout use."""
import sys,os
from pathlib import Path
import numpy as np
from baseline import prior
from planning import World,Planners,Plan
from scipy.io import loadmat
from plugins import GROUPS,NAMES,params
from events import Truth
from simulation import Leg,loop,COLS
p=Planners(sys.argv[1])
def run():
    w=World('Test')
    p.prepare([(w,m,{}) for m,u in GROUPS.values()])
    for g,(m,u) in GROUPS.items():
        a=p.plan(w,m)
        for mode in ('native','shared','fixed'):
            leg=Leg(w,a,'S1')
            if not leg.success: print('Plan failed',m);continue
            t=Truth(w,401,'base')
            h=None
            if u!='PID_MPC':
                h=p.controller();cfg=params(u);d=h.setup(NAMES[u],True,cfg,*w.crop(w.start),30401)
            trace,met,ev=loop(w,[leg],t,h,u,mode,'corrected_delta',{},401,set())
            print(g,mode,met['success'],met['failure_reason'],met['controller_error'],met['ticks'],*[round(float(met[k]),4) for k in
                  ('cte_rmse_m','terminal_error_m','terminal_error_rad','clearance_lower_m','wall_sim_s','callback_p99_ms')],flush=True)
            np.savetxt(Path(sys.argv[1])/(g+mode+'.csv'),trace,delimiter=',',header=','.join(COLS),comments='',fmt='%.9g')
            if h:h.clear()
try:run()
finally:p.close()
