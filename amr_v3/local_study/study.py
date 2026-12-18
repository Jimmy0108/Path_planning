"""Matched G10–G12 development experiments in SI, rad."""
from runner import Lab,World,ROUTES,ROOT,dump
from itertools import product
import random,sys
groups=['G10','G11','G12']
def design(stage):
    """Build matched route, policy, disturbance and seed tuples before execution."""
    if stage.startswith('Test'):
        yield ('Test',1,'shared','base',(),501)
        yield ('M6',1,'shared','blocked_lane',('lag',),501)
    if stage=='Ideal':
        for m,i in ROUTES:
            for mode in ('native','shared'):yield (m,i,mode,'base',(),501)
    if stage=='Stress':
        effects=('lag','noise','delay','drop','slip')
        for n in [1,2,4,5]:
            for m,i in [('M2',1),('M4',2)]:
                for seed in range(501,502 if n==1 else 531):yield (m,i,'shared','base',effects[:n],seed)
    if stage=='Events':
        yield ('M6',1,'shared','blocked_lane',('lag',),501)
        for m in ['M6','Crowd']:
            for seed in range(501,531):yield (m,1,'shared','yield',('lag',),seed)
def run(stage):
    """Archive reference hashes, run records, and verify identical path inputs."""
    jobs=list(design(stage));assert jobs
    lab=Lab(stage);dump(ROOT/stage/'design.json',jobs)
    try:
        for m,i,mode,sc,effects,seed in jobs:
            order=groups.copy();random.Random(seed+i).shuffle(order);pair=[]
            for g in order:
                rid='_'.join(map(str,[m,i,mode,sc,len(effects),seed,g]))
                r=lab.case(rid,stage,World(m,i),g,seed=seed,mode=mode,effects=effects,scenario=sc,
                    source='fresh' if m in ('Test','M6','Crowd') else 'P2',extra=dict(variant=sc if sc!='base' else mode+str(len(effects))))
                pair.append(r)
                if stage.startswith('Test'):print(rid,r['success'],r['failure_reason'],r.get('detours'),r.get('controller_error'))
            assert len(set(r['reference_hash'] for r in pair))==1
    finally:lab.close()
    assert len(lab.rows)==3*len(jobs)
    print(stage,'complete',len(lab.rows))
if __name__=='__main__':
    for s in sys.argv[1:]:run(s)
