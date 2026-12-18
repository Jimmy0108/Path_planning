"""Prospective common command shaping comparison. SI/rad."""
from shaped_runner import Lab,ROOT,World,dump,ROUTES
from tune11 import opt
import json,random
models=json.load(open(ROOT/'Tune11/selection.json'))['models']
models.update({g+'_guard':dict(a,guard=True) for g,a in models.items() if g!='G11_base'})
lab=Lab('Shape11')
dump(ROOT/lab.stage/'design.json',dict(models=models,seeds=[6201,6230],primary='complete feasibility; J on matched feasible runs',effects=opt['holdout_effects']))
try:
 for phase,routes,seeds,effects in [('ideal',ROUTES,[6200],[]),('stress',[('M2',1),('M4',2)],range(6201,6231),opt['holdout_effects'])]:
    lab.p.prepare([(World(m,k),'Hybrid',a) for m,k in routes for g,a in models.items() if g.startswith('G11')])
    for m,k in routes:
        for seed in seeds:
            order=list(models);random.Random(seed+k).shuffle(order)
            for label in order:
                lab.case(f'{phase}_{m}_{k}_{seed}_{label}',phase,World(m,k),'G6' if label.startswith('G6') else 'G11',seed=seed,effects=effects,adj=models[label],extra=dict(variant=label))
finally:lab.close()
print('done',len(lab.rows))
