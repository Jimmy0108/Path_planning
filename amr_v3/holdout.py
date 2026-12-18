"""P10. Freeze selected training candidates and only then materialize holdout maps."""
import sys,subprocess,json,random,time
from pathlib import Path
from storage import ROOT,sources,digest,dump,utc
from runner import Lab,World,GROUPS
from optimize import OPT,SEED,read_candidates,SEARCH,STAGES
from plugins import CFG
def core_hashes():
    """Hash the algorithms, parameters, map generator and compiled extensions."""
    relevant={'control.py','simulation.py','events.py','runner.py','planning.py','plugins.py','smoothing.py',
              'storage.py','guards.py','designs.py','optimize.py','holdout.py','env.sh','run.sh'}
    return {k:v for k,v in sources().items() if k in relevant or k.startswith(('native/','matlab/','configs/','build/'))}
def freeze():
    """Require a completed search and validation. No in-place retuning."""
    assert not (ROOT/'freeze.json').exists()
    assert not list(Path('inputs').glob('H*.mat'))
    assert json.loads((ROOT/'search_design_before_lhs.json').read_text())['sha256']==digest(OPT)
    for stage in STAGES:
        detail=json.loads((ROOT/('P9_'+stage)/'completed.json').read_text())
        assert len(detail['groups'])==9
        assert all(t['eval_count']==t['eval_budget'] for t in detail['groups'])
    selected={}
    for g in GROUPS:
        v=json.loads((ROOT/'P9_Validation'/f'{g}_result.json').read_text())['selection']
        if not v:
            selected[g]=dict(status='no_training_feasible',adjust=None)
            continue
        train=next(t for t in read_candidates(v['source_method'],g) if t['candidate']==v['source_candidate'])
        assert train['feasible'] and v['param_hash']==train['param_hash']==digest(v['adjust'])
        selected[g]=dict(status='validated' if v['feasible'] else 'train_feasible_validation_incomplete',
              adjust=v['adjust'],source=v['source_method'],train_candidate=train['candidate'],train_score=train['score'],
              validation_candidate=v['candidate'],valid_cases=v['valid_count'],validation_score=v['score'])
    order=[(m,seed,g) for seed in range(OPT['holdout_seed_start'],OPT['holdout_seed_start']+OPT['holdout_n'])
           for m in OPT['holdout'] for g in GROUPS if selected[g]['adjust'] is not None]
    random.Random(SEED+50).shuffle(order)
    record=dict(frozen_utc=utc(),design=OPT,protocol=CFG,selected=selected,source_hashes=core_hashes(),
           schedule=order,exclusions=[g for g in selected if selected[g]['status']!='validated'])
    dump(ROOT/'freeze.json',record)
    print('FROZEN',digest(record),'scenarios',len(order),'validation exceptions',record['exclusions'],flush=True)
def evaluate():
    """Run one immutable, paired confirmatory campaign. No repeated seed/map/group tuples."""
    frozen=json.loads((ROOT/'freeze.json').read_text())
    assert frozen['source_hashes']==core_hashes()
    assert frozen['design']==OPT and frozen['protocol']==CFG and not (ROOT/'P10').exists()
    assert not list(Path('inputs').glob('H*.mat'))
    subprocess.run(['matlab','-singleCompThread','-batch',"addpath('matlab'); worlds('holdout')"],check=True)
    lab=Lab('P10');code=digest(frozen);sel=frozen['selected']
    try:
        work=[(World(m),GROUPS[g][0],v['adjust']) for m in OPT['holdout'] for g,v in sel.items() if v['adjust'] is not None]
        lab.p.prepare(work)
        for m,seed,g in frozen['schedule']:
            lab.case(f'{m}_{seed}_{g}','holdout',World(m),g,seed=seed,mode=OPT['mode'],s=OPT['smoother'],
                 model=OPT['model'],effects=OPT['holdout_effects'],adj=sel[g]['adjust'],
                 extra=dict(freeze_hash=code,qualification=sel[g]['status'],selected_method=sel[g]['source']))
    finally:lab.close()
    assert len(lab.rows)==len(frozen['schedule'])==len(set(map(tuple,frozen['schedule'])))
    print('HOLDOUT COMPLETE',len(lab.rows),code,flush=True)
if __name__=='__main__':
    for action in sys.argv[1:]:{'freeze':freeze,'evaluate':evaluate}[action]()
