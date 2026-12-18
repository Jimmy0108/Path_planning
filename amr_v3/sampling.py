"""Repeated stochastic P5 controller comparisons. P5 already contains seed 401."""
from runner import Lab,World,ROUTES,GROUPS
from robustness import SEEDS
from storage import dump,ROOT
import random
def run():
    """Additional MPPI replicas. No repeated deterministic baselines."""
    order=[(m,i,mode,seed,g) for m,i in ROUTES for mode in ['fixed','native','shared']
                     for seed in SEEDS[1:] for g in ['G4','G9']]
    random.Random(723).shuffle(order)
    lab=Lab('P5_MPPI')
    dump(ROOT/lab.stage/'design.json',order)
    try:
        for m,i,mode,seed,g in order:
            w=World(m,i)
            lab.case(f'{m}_{i}_{g}_{mode}_{seed}','local_global',w,g,mode=mode,source='P2',seed=seed)
    finally:lab.close()
    print('P5_MPPI complete',len(lab.rows))
if __name__=='__main__':run()
