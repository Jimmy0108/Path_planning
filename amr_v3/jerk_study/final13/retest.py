"""Run paired frozen kinematic cases, skipping completed pairs on restart."""
import argparse, json, time
from pathlib import Path
import model_runner as driver
from campaign import Lab, World, full
from pedestrian import Pedestrian
from storage import ROOT, sources, digest

def main():
    frozen = Path('../results/freeze.json')
    f = json.loads(frozen.read_text())
    group, cfg = f['selected']['G11J']
    scenarios = {'stay','early','late'}
    jobs = {(p if p != 'new_maps' else m, seed):(m, sc, ef)
            for stage in ('Confirm','Dynamic') for m,seed,g,p,sc,ef in f['schedule'][stage] if g=='G11J'}
    jobs.update({(s,i):('M6',s,full) for s in scenarios for i in range(9101,9131)})
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenario', choices=sorted({k[0] for k in jobs}))
    parser.add_argument('seeds',type=int,nargs='*',help='default: first seed only')
    parser.add_argument('--all',action='store_true',help='all seeds of this scenario')
    args=parser.parse_args()
    p=args.scenario
    available=sorted(i for s,i in jobs if s==p)
    if args.seeds and args.all or not set(args.seeds)<=set(available):
        parser.error(f'choose --all or specific seeds from {available[0]}..{available[-1]}')
    if p in scenarios:
        driver.Truth=Pedestrian
    version=digest([digest(f),sources(),digest(Path('inputs',jobs[p,available[0]][0]+'.mat').read_bytes())])[:16]
    for seed in (available if args.all else args.seeds or available[:1]):
        m,sc,ef=jobs[p,seed]
        prefix=f'Retest_{version}_{p}_{seed}_'
        done=next(ROOT.glob(prefix+'*/pair.json'),None)
        if done:
            print('Previously completed',done)
            continue
        lab=Lab(prefix+str(time.time_ns()))
        try:
            for variant,controller in [('G11J',group),('G13','G13')]:
                lab.case(f'{p}_{seed}_{variant}',p,World(m),controller,seed=seed,effects=ef,scenario=sc,adj=cfg,extra=dict(variant=variant))
        finally:
            lab.close()
        assert len(lab.rows)==2
        outcomes=[{k:r.get(k) for k in ('variant','feasible','infeasibility','distance_m','elapsed_s','detours')} for r in lab.rows]
        dest=ROOT/lab.stage/'pair.json'
        temp=dest.with_suffix('.tmp')
        temp.write_text(json.dumps(outcomes,indent=2,default=str))
        temp.rename(dest)
        print(dest, outcomes)

if __name__=='__main__':
    main()
