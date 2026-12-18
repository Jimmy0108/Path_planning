"""Freeze fixed pilot design for P9 extension. Units m,s,rad; no robot interfaces."""
from pathlib import Path
from campaign import opt,ROOT,old,full,six,v3,dump,digest,batch,ROUTES,target
from refine import same_filter,as_rpp
import json
def select():
    """Apply identical downstream design to all J variants. Return SI parameter maps."""
    f=ROOT/'MotionPilot'/'selection.json'
    choice=json.loads(f.read_text())['cfg']
    arch={g:g.removesuffix('J') for g in ['G10','G11','G12','G6J','G8J','G11J']}
    factors={g:opt['factors']['G6'] if g=='G6J' else
          ['speed','Kp','lambda_D','lambda_S'] if g in ('G10','G12') else opt['factors']['G8'] for g in arch}
    fixed={'G10':{},'G11':{},'G12':{},'G6J':same_filter(choice,{}),
        'G8J':as_rpp(choice),'G11J':choice.copy()}
    for g in fixed:
        for k in factors[g]:fixed[g].pop(k,None)
    assert set(fixed['G6J'])<=set(fixed['G8J'])<=set(fixed['G11J'])
    assert all(fixed['G6J'][k]==fixed['G8J'][k]==fixed['G11J'][k] for k in fixed['G6J'])
    return dict(architecture=arch,fixed=fixed,factors=factors,pilot_hash=digest(f.read_bytes()),
        note='Proposed, Kinematic Simulation. J = adaptive command odometry, actuator governor, contiguous RPP window, precision approach. G11J adds PID and MPC preview. G10-G12 use original common dock. Original P9 factors, search budget and scoring retained. Pilot engineering not counted as optimizer calls.')
if __name__=='__main__':dump('configs/extension.json',select())
