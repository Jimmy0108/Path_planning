"""One-time frozen, matched simulation and dynamic probes. All data SI, rad, ms."""
from pathlib import Path
from collections import Counter
import json,random,subprocess,sys,shutil
from storage import digest,dump,utc,ROOT,sources
from campaign import opt,full,six,old,v3,augment,report
from model_runner import Lab,World,GROUPS
from designs import extension,OPT,decode
from optimize import STAGES,SEARCH,read_candidates
from refine import as_rpp
from plugins import CFG
MAPS=['H3','H4','H5']
SEEDS=list(range(7101,7198))
DYNAMIC=['G6','G6plus','G11plus','G12','G6J','G8J','G8matched','G11J']
FROZEN=ROOT/'freeze.json'
def read(p):
    """Read a UTF-8 JSON document without modifying it."""
    return json.loads(Path(p).read_text())
def core():
    """Identify executing algorithms, fixed designs, generator, native plugins and tests."""
    relevant={'campaign.py','configure.py','confirm.py','control.py','model_sim.py','events.py',
              'model_runner.py','planning.py','plugins.py','smoothing.py','storage.py','baseline.py',
              'guards.py','designs.py','optimize.py','detour.py','motion.py','refine.py','env.sh','run.sh'}
    files={k:v for k,v in sources().items() if k in relevant or k.startswith(('native/','matlab/','configs/','build/','tests/'))}
    files['EXPERIMENT.md']=digest(Path('EXPERIMENT.md').read_bytes())
    return files
def models():
    """Check P9 budgets, design, selection and validation before any holdout use."""
    assert digest(OPT)==read(ROOT/'search_design_before_lhs.json')['sha256']
    old_freeze=read('configs/frozen9.json')
    assert opt==old_freeze['design'] and CFG==old_freeze['protocol']
    labels=extension['architecture']
    for stage in STAGES:
        for p,groups in [(Path('../results'),set(v3)),(ROOT,set(labels))]:
            history=read(p/('P9_'+stage)/'completed.json')['groups']
            assert {r['group'] for r in history}==groups
            for r in history:
                assert r['eval_count']==r['eval_budget']
                assert r['eval_count']==dict(LHS=30,Morris=50,Sobol=512,NSGA2=80,ScalarEA=80,Parzen=80,Validation=3)[stage]
    chosen={k:[k,a] for k,a in v3.items()}
    qualification={k:v['status'] for k,v in old_freeze['selected'].items()}
    for key,base in labels.items():
        v=read(ROOT/'P9_Validation'/(key+'_result.json'))['selection']
        assert v is not None and v['source_method'] in SEARCH
        train=next(t for t in read_candidates(v['source_method'],key) if t['candidate']==v['source_candidate'])
        assert train['feasible'] and train['param_hash']==v['param_hash']==digest(v['adjust'])
        assert decode(key,v['X'])==v['adjust']
        chosen[key]=[base,v['adjust']]
        qualification[key]='validated' if v['feasible'] else 'train_feasible_validation_incomplete'
    a=chosen['G11J'][1]
    chosen.update(G6plus=['G6',six],G11plus=['G11',old],G8matched=['G8',as_rpp(a)],
                  G11shared=['G11',dict(a,fine_dock=False)])
    qualification.update(G6plus='prior_guard',G11plus='prior_guard',G8matched='matched_ablation',G11shared='matched_ablation')
    assert len(chosen)==19 and set(chosen)==set(qualification)
    return chosen,qualification
def conditions(stage,labels):
    """Paired map, seed, configuration label, experimental condition and effects."""
    if stage=='Confirm':
        jobs=[(m,seed,g,'new_maps','base',full) for m in MAPS for seed in SEEDS for g in labels]
    elif stage=='Dynamic':
        jobs=[]
        for g in DYNAMIC:
            for seed in range(8101,8131):
                for m in ['M6','Crowd','Door']:
                    for count in ([1,5] if m=='M6' else [5]):
                        jobs.append((m,seed,g,m+('_lag' if count==1 else '_full'),'yield' if m!='Door' else 'base',full[:count]))
            for m,tag in [('M6','blocked_lane'),('Door','door_timeout'),('Door','door_stale')]:
                jobs.append((m,8100,g,tag,tag,['lag']))
    else:raise ValueError(stage)
    random.Random(7007 if stage=='Confirm' else 8070).shuffle(jobs)
    assert len({(m,seed,g,phase) for m,seed,g,phase,sc,ef in jobs})==len(jobs)
    return jobs
def freeze():
    """Lock labels and schedules without materializing holdout imagery or paths."""
    assert not FROZEN.exists() and not list(Path('inputs').glob('H*.mat'))
    chosen,status=models()
    assert all(read('reports/integrity/'+k+'.json')['runs']==n for k,n in
               [('MotionPilot',279),('PairedPilot',450),('Aim',279),('Precision',375)])
    schedules={stage:conditions(stage,chosen) for stage in ('Confirm','Dynamic')}
    rec=dict(time_utc=utc(),design=OPT,source_hashes=core(),selected=chosen,qualification=status,
        maps=MAPS,paired_seeds=SEEDS,confidence_note='97 matched seeds per map; conservative 95% half width 0.10',
        schedule=schedules,primary=['G11J vs G6plus','G11J vs G6J'],level='Kinematic Simulation',evidence='Proposed')
    dump(FROZEN,rec)
    print('Frozen',digest(rec),{k:len(v) for k,v in schedules.items()},status,flush=True)
def prepare():
    """Only after freeze, create the three new MATLAB maps in m,rad, once."""
    meta=read(FROZEN)
    assert meta['source_hashes']==core()
    assert not list(Path('inputs').glob('H*.mat'))
    subprocess.run(['matlab','-singleCompThread','-batch',"addpath('matlab'); independentMaps()"],check=True)
    assert {p.stem for p in Path('inputs').glob('H*.mat')}==set(MAPS)
    dump(ROOT/'new_maps.json',{m:dict(sha256=digest(Path('inputs',m+'.mat').read_bytes()),geometry=World(m).map_hash) for m in MAPS})
def evaluate(stage):
    """Run a unique, staggered closed-loop scenario, never omit or replace a failed run."""
    f=read(FROZEN);schedule=f['schedule'][stage];sel=f['selected']
    assert f['source_hashes']==core() and f['design']==OPT
    assert all(digest(Path('inputs',k+'.mat').read_bytes())==v['sha256'] for k,v in read(ROOT/'new_maps.json').items())
    assert not (ROOT/stage).exists()
    assert len(schedule)==(5529 if stage=='Confirm' else 984)
    lab=Lab(stage);code=digest(f)
    dump(ROOT/stage/'design.json',dict(variants=sel,freeze=code,stage=stage,n=len(schedule)))
    try:
        jobs=[(World(m,i),GROUPS[sel[g][0]][0],sel[g][1])
            for m,g in sorted({(m,g) for m,seed,g,*_ in schedule}) for i in ([2,3] if m=='Door' else [1])]
        lab.p.prepare(jobs)
        for m,seed,label,phase,sc,ef in schedule:
            base,cfg=sel[label]
            lab.case(f'{phase}_{m}_{seed}_{label}',phase,World(m),base,seed=seed,effects=ef,scenario=sc,
                adj=cfg,extra=dict(variant=label,qualification=f['qualification'][label],freeze_hash=code))
    finally:lab.close()
    assert len(lab.rows)==len(schedule)
    report(lab.rows)
    dump(ROOT/stage/'completed.json',dict(stage=stage,n=len(schedule),timestamp=utc(),freeze_hash=code))
    print('Complete',stage,len(schedule),code,flush=True)
if __name__=='__main__':
    for arg in sys.argv[1:]:
        if arg=='freeze':freeze()
        elif arg=='maps':prepare()
        else:evaluate(arg)
