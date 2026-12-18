"""G13 early development only, frozen Aim gains, SI, rad."""
from pedestrian import *
cfg=json.load(open('../results/Aim/selection.json'))['cfg']
lab=Lab(sys.argv[1])
try:
    dump(ROOT/lab.stage/'design.json',dict(cfg=cfg,level='Kinematic Simulation',evidence='Proposed',source='Aim development'))
    for sc in sys.argv[2:]:
        driver.Truth=Pedestrian if sc in ('stay','early','late') else Truth
        m='Crowd' if sc=='crowd' else 'M6'
        for seed in range(9001,9031):
            lab.case(f'{sc}_{seed}',sc,World(m),'G13',seed=seed,effects=full,scenario='yield' if sc in ('crowd','cross') else sc,adj=cfg,extra=dict(variant='G13'))
finally:lab.close()
report(lab.rows)
