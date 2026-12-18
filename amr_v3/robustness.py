"""P7-P8 paired perturbations and events. Seeds have no SI unit."""
from collections import Counter
from itertools import product
import random,sys,time
from pathlib import Path
from runner import Lab,World,GROUPS,CFG,dump,ROOT
from plugins import P
N=CFG['simulator']['pilot_paired_n']
SEEDS=list(range(401,401+N))
ALL=('lag','noise','delay','drop','slip')
def experiments(stage):
    """Design is generated before outcomes. Reuse deterministic baselines instead of pseudoreplication."""
    if stage=='P7':
        for name,idx in [('M2',1),('M4',2)]:
            for effect in [(),('lag',),('noise',),('delay',),('drop',),('slip',),ALL]:
                label='ideal' if not effect else 'all' if len(effect)>1 else effect[0]
                for seed in SEEDS:
                    groups=list(GROUPS)
                    random.Random(751+seed).shuffle(groups)
                    for g in groups:
                        stochastic=g in ['G4','G9'] or bool({'noise','drop','slip'}.intersection(effect))
                        if seed!=SEEDS[0] and not stochastic:continue
                        yield dict(rid=f'{name}_{idx}_{label}_{seed}_{g}',exp='disturbance',name=name,idx=idx,
                                   g=g,effects=effect,source='P2',seed=seed,
                                   extra={'variant':label,'stochastic':stochastic})
    elif stage=='P8':
        for name,scenario in [('M6','reactive'),('M6','yield'),('Crowd','reactive'),('Crowd','yield'),
                             ('Door','door_valid'),('Door','door_stale'),('Door','door_timeout')]:
            for seed in SEEDS if scenario not in ('door_stale','door_timeout') else SEEDS[:1]:
                groups=list(GROUPS)
                random.Random(888+seed).shuffle(groups)
                for g in groups:
                    yield dict(rid=f'{name}_{scenario}_{seed}_{g}',exp='events',name=name,idx=1,
                               g=g,effects=('lag',),scenario=scenario,seed=seed,
                               extra={'negative_control':scenario in ('door_stale','door_timeout'),'variant':scenario})
    else:raise ValueError(stage)
def run(stage):
    """Run exactly the scheduled trials, logging complete-case and failed outcomes."""
    requests=list(experiments(stage))
    print('Scheduling',stage,len(requests),Counter(d['g'] for d in requests),flush=True)
    lab=Lab(stage)
    dump(ROOT/stage/'design.json',requests)
    try:
        if stage=='P8':
            lab.p.prepare([(World(n,i),m,{}) for n,i in [('M6',1),('Crowd',1),('Door',2),('Door',3)] for m,u in GROUPS.values()])
        for job in requests:
            w=World(job.pop('name'),job.pop('idx'))
            lab.case(**job,w=w)
    finally:lab.close()
    print(stage,'complete',len(lab.rows),Counter(r['failure_reason'] for r in lab.rows),flush=True)
if __name__=='__main__':
    for stage in sys.argv[1:]:run(stage)
