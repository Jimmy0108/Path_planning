"""Proposed paired development and verification experiments. SI, rad, ms."""
from pathlib import Path
from collections import defaultdict,Counter
from model_runner import Lab,World,dump,ROOT,ROUTES,GROUPS
from storage import digest,utc
import json,random,time,sys
import numpy as np
models=json.load(open('configs/model11.json'))['models']
v3={k:v['adjust'] for k,v in json.load(open('configs/frozen9.json'))['selected'].items()}
opt=json.load(open('configs/optimization.json'))
full=opt['holdout_effects']
old=models['G11_tuned_guard']
six=models['G6_guard']
target=[('M2',1),('M4',2)]
def score(r):
    """Unmodified v3 mission score, dimensionless. Exclude infeasible trials."""
    assert r['feasible']
    return sum(r[k]*w/opt['engineering_scales'][k] for k,w in opt['weights'].items())
def augment(r):
    """Extend a copy of a row with ms, cm and degree-labelled derived columns."""
    r=r.copy()
    if r['ticks']:
        r['resource_ms']=r['planning_ms']+r['smooth_ms']+r['ticks']*r['callback_mean_ms']
        r['global_cm']=100*r['cte_rmse_m']
        r['yaw_deg']=np.rad2deg(r['terminal_error_rad'])
        r['position_cm']=100*r['terminal_error_m']
        if r['feasible']:r['J']=score(r)
    return r
def report(rows):
    """Development summary by variant, full feasibility then conditional means."""
    allrows=defaultdict(list)
    for r in rows:allrows[r['experiment'],r['variant']].append(augment(r))
    fields='distance_m global_cm navigation_time_s jerk_rms_mps3 angular_jerk_rms_radps3 yaw_deg position_cm clearance_lower_m compute_mean_ms resource_ms planning_ms J'.split()
    print('phase / variant / feasible / n /',' '.join(fields))
    for (stage,g),rr in sorted(allrows.items()):
        ok=[r for r in rr if r['feasible']]
        print(stage,g,len(ok),len(rr),*(round(np.mean([r[k] for r in ok]),4) for k in fields if ok),dict(Counter(r['infeasibility'] for r in rr if not r['feasible'])),flush=True)
def batch(stage,variants,phases,details=None):
    """Execute one uniquely named experiment. Variants map names to group and SI settings."""
    lab=Lab(stage)
    dump(ROOT/stage/'design.json',dict(created=utc(),variants=variants,phases=phases,details=details))
    try:
        jobs=[(World(m,i),GROUPS[g][0],cfg) for ph,routes,seeds,effects,scenario in phases
          for m,i in routes for g,cfg in variants.values() if m!='Door']
        if any(m=='Door' for ph,routes,*_ in phases for m,i in routes):
            jobs.extend((World('Door',j),GROUPS[g][0],cfg) for j in [2,3] for g,cfg in variants.values())
        lab.p.prepare(jobs)
        for ph,routes,seeds,effects,scenario in phases:
            for m,i in routes:
                for seed in seeds:
                    order=list(variants)
                    random.Random(10000*seed+100*i+sum(map(ord,m))).shuffle(order)
                    for name in order:
                        g,cfg=variants[name]
                        lab.case(f'{ph}_{m}_{i}_{seed}_{name}',ph,World(m,i),g,seed=seed,effects=effects,
                            scenario=scenario,adj=cfg,extra=dict(variant=name))
    finally:lab.close()
    n=len(variants)*sum(len(seeds)*len(maps) for ph,maps,seeds,effects,sc in phases)
    assert len(lab.rows)==n
    report(lab.rows)
    print('complete',stage,n,flush=True)
if __name__=='__main__':
    for stage in sys.argv[1:]:report(map(json.loads,open(ROOT/stage/'ledger.jsonl')))

