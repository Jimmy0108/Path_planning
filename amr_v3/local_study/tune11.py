"""G11 development tuning vs frozen G6. SI, rad and explicitly marked ms."""
import json,random
from pathlib import Path
from scipy.stats import qmc
import numpy as np
from runner import Lab,World,ROOT,dump,digest,ROUTES,write_rows
from storage import utc
opt=json.load(open('../configs/optimization.json'))
g6=json.load(open('../results/freeze.json'))['selected']['G6']['adjust']
bounds=dict(speed=(.42,.50),lookahead=(.38,.84),reg_radius=(.6,1.4),Kp=(.25,.6),Ki=(.4,2.5),Kd=(.001,.012),R=(.1,.9),S=(.05,1.),lambda_D=(.4,2.),lambda_S=(.1,1.4))
design=[{k:float(l+(h-l)*v) for (k,(l,h)),v in zip(bounds.items(),x)} for x in qmc.LatinHypercube(len(bounds),seed=11616).random(30)]
def cost(r):
    """Dimensionless engineering score using v3 weights."""
    vals=dict(r,resource_ms=r['planning_ms']+r['smooth_ms']+r['ticks']*r['callback_mean_ms'])
    return sum(vals[k]*w/opt['engineering_scales'][k] for k,w in opt['weights'].items())
def main():
    """Three training missions, six validation missions, then new paired test seeds."""
    lab=Lab('Tune11');folder=ROOT/lab.stage
    dump(folder/'design.json',dict(opt=opt,bounds=bounds,design=design,g6=g6,rule='3 lowest J feasible train then lowest feasible validation J',test=['M2_1','M4_2',6101,6130]))
    history=[]
    def assess(i,split):
        routes=opt[split];rows=[]
        for (m,j),seed in zip(routes,opt[split+'_seeds']):
            rows.append(lab.case(f'{split}_{i}_{m}_{j}',split,World(m,j),'G11',seed=seed,effects=['lag'],adj=design[i],extra=dict(candidate=i)))
        valid=sum(t['feasible'] for t in rows)
        J=float(np.mean([cost(r) for r in rows])) if valid==len(rows) else None
        history.append(dict(split=split,candidate=i,n=len(rows),valid=valid,J=J,**design[i]))
        return (J if J is not None else np.inf,i)
    try:
        lab.p.prepare([(World(*m),'Hybrid',a) for m in opt['train'] for a in design])
        top=[i for j,i in sorted(assess(i,'train') for i in range(30)) if np.isfinite(j)][:3]
        assert top
        j,i=min(assess(i,'validation') for i in top)
        write_rows(folder/'candidates.csv',history)
        assert np.isfinite(j)
        models={'G6':g6,'G11_base':{},'G11_tuned':design[i]}
        dump(folder/'selection.json',dict(utc=utc(),models=models,winner=i,J=j))
        print('selected',i,j,models,flush=True)
        for phase,routes,seeds,effects in [('ideal',ROUTES,[6100],[]),('stress',[('M2',1),('M4',2)],range(6101,6131),opt['holdout_effects'])]:
            lab.p.prepare([(World(m,k),'Hybrid',a) for m,k in routes for a in [{},design[i]]])
            for m,k in routes:
                for seed in seeds:
                    order=list(models);random.Random(seed+k).shuffle(order)
                    for label in order:
                        lab.case(f'{phase}_{m}_{k}_{seed}_{label}',phase,World(m,k),'G6' if label=='G6' else 'G11',seed=seed,effects=effects,adj=models[label],extra=dict(variant=label))
    finally:lab.close()
    print('done',len(lab.rows))
if __name__=='__main__':main()
