"""Offline test, SI and rad. Verify planner endpoints and blocked doorway."""
import sys
from planning import Planners,World
p=Planners(sys.argv[1])
try:
    req=[(World(id),m,{}) for id in ('Test','Block') for m in ('Grid','Hybrid','PaperGrid','NavFn','Smac2D','SmacHybrid')]
    p.prepare(req)
    for w,m,a in req:
        out=p.plan(w,m,a)
        print(w.id,m,out.info['plan_success'],out.info['raw_clearance_lower_m'],out.info['plan_failure'])
        assert out.info['plan_success']==(w.id=='Test')
finally:p.close()
