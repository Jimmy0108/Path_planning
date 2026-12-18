"""Synthetic candidate ledgers exercise all evaluation engines. Never use for study data."""
import tempfile,sys,json,os
import numpy as np
from pathlib import Path
import optimize as opt
from plugins import GROUPS
from designs import decode,OPT,extension
from planning import arguments
class FakePlanner:
    """Mock aggregator with no runtime measurements."""
    def prepare(self,_): pass
class Fixture:
    def __init__(self,stage):
        self.p=FakePlanner();self.stage=stage
        (opt.ROOT/stage).mkdir()
    def case(self,rid,method,w,group,**kwargs):
        params=kwargs['adj'];v=params['speed'];good=v<.475
        return dict(run_id=rid,success=good,feasible=good,infeasibility='' if good else 'infeasible',
                    length_m=10+v,cte_rmse_mps=0.,cte_rmse_m=.01+(.5-v)*.2,navigation_time_s=10/v,
                    planning_ms=1.,smooth_ms=.3,callback_mean_ms=.1,jerk_rms_mps3=v*v,
                    ticks=500,clearance_lower_m=.2,collision_count=0,monitor_count=0,
                    terminal_error_m=0.,miss_fraction=0.)
def test():
    """Exercise each group and stage, no candidate is sent to a plugin."""
    for g in OPT['factors']:
        base=extension['architecture'].get(g,g)
        planner,controller=GROUPS[base]
        low=decode(g,[.1]*4)
        for i in range(4):
            alt=decode(g,[.7 if j==i else .1 for j in range(4)])
            assert (arguments(planner,alt)!=arguments(planner,low) or
                (controller=='PID_MPC' and any(alt.get(k)!=low.get(k) for k in ['speed','Kp','R','lookahead'])) or
                (controller!='PID_MPC' and arguments(controller,alt)!=arguments(controller,low)))
    with tempfile.TemporaryDirectory(prefix='amr_optimizer_unit_') as tmp:
        opt.ROOT=Path(tmp)
        for stage in opt.STAGES:
            lab=Fixture('P9_'+stage)
            job=opt.Evaluation(lab,'G11J',stage)
            report=job.run()
            assert report['eval_count']==report['eval_budget'] and report['feasible_count']>0
            if stage in opt.SEARCH:
                recs=opt.read_candidates(stage,'G11J')
                assert opt.nominate(recs)['feasible'] and len(recs)==80
            if stage=='Validation':assert report['selection']['feasible']
    print('All parameters active. Candidate counts, feasibility and validation selection passed.')
if __name__=='__main__':test()
