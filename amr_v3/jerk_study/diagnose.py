"""Proposed / Kinematic Simulation. Retrospective jerk analysis in SI."""
import json
from pathlib import Path
import numpy as np
from baseline import write_rows
from model_sim import IDX,dt

def segments(base,phase,variant):
    """Read recorded twists (m/s, rad/s), return pooled squared jerk by stage."""
    trace=[]
    for r in map(json.loads,open(base/'ledger.jsonl')):
        if (r['experiment'],r['variant'])!=(phase,variant) or not r['feasible']:continue
        a=np.loadtxt(base.parent/r['run_id']/'ticks.csv.gz',skiprows=1,delimiter=',')
        x={k:a[:,i] for k,i in IDX.items()}
        stage=x['stage'][1:]
        state=np.where(stage==0,np.where(x['t_s'][1:]<1.5,0,1),np.where(stage==1,2,3))
        j=np.diff(np.r_[0.,x['actual_v']],2)/dt**2
        jw=np.diff(np.r_[0.,x['actual_omega']],2)/dt**2
        assert abs(np.sqrt((j*j).mean())-r['jerk_rms_mps3'])<1e-6
        trace.append(np.array([state,j*j,jw*jw,abs(np.diff(x['rpp_v_mps']))>.02]))
    z,j,jw,jump=np.hstack(trace)
    for i,name in enumerate(['start_<1.5s','track_>=1.5s','dock','other','rpp_jump_>0.02_mps']):
        b=z==i if i!=4 else jump>0
        yield dict(batch=base.name,stage=phase,variant=variant,segment=name,n=len(trace),ticks=int(b.sum()),
            proportion=b.mean(),linear_share=j[b].sum()/j.sum(),angular_share=jw[b].sum()/jw.sum(),
            evidence='Proposed',level='Kinematic Simulation')
if __name__=='__main__':
    base=Path('../local_study/results/Model11')
    write_rows('reports/old_segments.csv',[r for phase in ('ideal','stress') for g in ('G11_tuned_guard','G6_guard') for r in segments(base,phase,g)])
