"""Assemble public tables without treating infeasible or failed trials as missing-at-random."""
from pathlib import Path
import json,csv,sys,collections
import numpy as np
from inference import read,ROOT,by,condition,summarized,compare_sets,delta,count_summary,describe,normalize,AB
from baseline import write_rows,BASE
from storage import dump
from plugins import GROUPS
from optimize import STAGES,SEARCH,read_candidates,OPT
INDEX=('run_id stage experiment map_id route group variant smoother mode controller model scenario effects seed evidence level '
       'qualification candidate optimizer reference_hash raw_hash config_hash plan_success success feasible failure_reason infeasibility '
       'fallback fallback_reason ticks length_m raw_length_m reference_length_m distance_m planning_ms expanded smooth_ms '
       'clearance_lower_m clearance_sampled_m dynamic_lower_m collision_count monitor_count cte_rmse_m cte_p95_m '
       'yaw_rmse_rad terminal_error_m terminal_error_rad velocity_rmse_mps jerk_rms_mps3 navigation_time_s elapsed_s '
       'wheel_peak_radps wheel_accel_peak_radps2 actuator_feasible ground_within_envelope compute_p95_ms callback_p99_ms '
       'deadline_misses miss_fraction door_wait_s yield_s switch_ms solver_status solver_limit_count').split()
BATCHES=['P2','P3','P3_control','P4','P4_control','P4_recovery','P5','P6','P7','P8','P5_MPPI','Eq24','Eq24_segments','P6_segments','P6_PID','P3_LHS']+['P9_'+m for m in STAGES]+['P10']
def export(folder,filename,rows):
    """UTF-8 CSV, one header row. Values already carry units in column names."""
    if rows:write_rows(folder/(filename+'.csv'),normalize(rows))
def summary_optimization(folder,stages):
    """Cross-check budgets, export sensitivity and fully feasible Pareto archive."""
    summary=[];pareto=[];sensitivity=[];history=[];winners=[];detail=[]
    for name in STAGES:
        stage='P9_'+name
        if stage not in stages:continue
        path=ROOT/stage
        result=json.loads((path/'completed.json').read_text())
        if name in ['Sobol','Morris']:
            with (path/'sensitivity.csv').open(encoding='utf-8-sig') as f:
                for s in csv.DictReader(f):sensitivity.append(dict(method=name,evidence='Proposed',level='Kinematic Simulation',**s))
        for rep in result['groups']:
            g=rep['group']
            assert rep['eval_count']==rep['eval_budget']
            recs=read_candidates(name,g) if rep['eval_count'] else []
            assert len(recs)==rep['eval_count']
            assert len({t['candidate'] for t in recs})==len(recs)
            ok=[r for r in recs if r['feasible']]
            summary.append({k:v for k,v in rep.items() if not isinstance(v,(list,dict))}|
                 dict(evidence='Proposed',level='Kinematic Simulation',best_score=min((t['score'] for t in ok),default=None),
                      feasible_rate=len(ok)/len(recs) if recs else None))
            for r in recs:
                history.append({k:v for k,v in r.items() if k not in ('X','adjust','started_utc','ids','reasons')}|
                         {'params':json.dumps(r['adjust'],sort_keys=True),'reasons':json.dumps(r['reasons'])})
            if name in SEARCH:
                f=json.loads((path/(g+'_pareto.json')).read_text())
                for r in f:
                    assert r['feasible'] and not r['violation']
                    assert not any(all(q[k]<=r[k] for k in OPT['objectives']) and any(q[k]<r[k] for k in OPT['objectives']) for q in ok)
                    pareto.append({k:r[k] for k in ('group','method','candidate','generation','score','evidence','level',*OPT['weights'])}|
                         {'nominated':r['candidate']==rep['nomination'],'parameters':json.dumps(r['adjust'])})
            if name=='Validation':
                for r in recs:
                    detail.append({k:r[k] for k in ('group','source_method','source_candidate','candidate','train_score','score','feasible',
                         'valid_count','success_count','total_count','conditional_score','evidence','level',*OPT['weights'])}|
                         {'chosen':r['candidate']==rep['selection']['candidate'],'parameters':json.dumps(r['adjust'])})
    if (ROOT/'freeze.json').exists():
        for g,sel in json.loads((ROOT/'freeze.json').read_text())['selected'].items():
            winners.append(dict(group=g,**{k:v for k,v in sel.items() if k!='adjust'},parameters=json.dumps(sel['adjust']),
                            evidence='Proposed',level='Kinematic Simulation'))
    for filename,rows in [('optimization_summary',summary),('pareto',pareto),('sensitivity',sensitivity),
                          ('optimizer_history',history),('validation',detail),('selection',winners)]:
        export(folder,filename,rows)
def build(folder,stages):
    """Only read closed stages. Any count mismatch fails loudly."""
    folder=Path(folder);folder.mkdir(exist_ok=False,parents=True)
    counts=[];metrics=[];comparisons=[];failures=[];inventory=[];cases={}
    with (folder/'run_index.csv').open('x',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,INDEX,extrasaction='ignore');writer.writeheader()
        for stage in stages:
            records=read(stage)
            if not records:continue
            writer.writerows(records)
            inventory.append(dict(stage=stage,**count_summary(records)))
            reasons=collections.Counter()
            for r in records:
                r['arm']=condition(r) if not stage.startswith('P9_') and not stage.startswith('Eq24') else r['group']
                failure=r.get('infeasibility') or r['failure_reason']
                if failure:
                    reasons[(r['group'],r.get('mode',''),r.get('variant',''),failure,r.get('controller_error',''))]+=1
            failures.extend(dict(stage=stage,group=g,mode=m,variant=v,reason=reason,detail=msg,n=n)
                         for (g,m,v,reason,msg),n in sorted(reasons.items()))
            if stage.startswith('P9_'):continue
            if stage.startswith('Eq24'):
                with (ROOT/stage/'summary.csv').open(encoding='utf-8-sig') as src:
                    sweep=list(csv.DictReader(src))
                table=[]
                for key,part in by(sweep,'w_v').items():
                    table.append(dict(w_v=float(key[0]),n=len(part),evidence='Reproduced',level='Offline',
                                **{k:np.mean([float(r[k]) for r in part]) for k in
                                ['length_m','clearance_lower_m','mean_dv_m','planning_ms','expanded','max_node_term_on_skeleton_m']}))
                export(folder,stage.lower(),sorted(table,key=lambda r:r['w_v']))
                continue
            if stage=='P2':
                cases['P2_negative']=[r for r in records if r['map_id']=='Block']
                records=[r for r in records if r['map_id']!='Block']
            if stage=='P4_recovery':
                cases['P4_retry']=[r for r in records if r['experiment']=='resampling_fallback']
                records=[r for r in records if r['experiment']=='compatibility_guard']
            if stage=='P5_MPPI':
                records=[t for t in cases['P5'] if t['group'] in ('G4','G9')]+records
            cases[stage]=records
    for stage,records in cases.items():
        c,m=summarized(records,stage);counts+=c;metrics+=m
        if stage in ('P2_negative','P4_retry'):continue
        comparisons.extend(compare_sets(records,stage))
    if 'P6_segments' in cases and 'P6' in cases:
        for model in ['literal_omegaN0','corrected','corrected_delta']:
            comparisons.extend(delta([r for r in cases['P6_segments'] if r['model']==model],
                [r for r in cases['P6'] if r['model']==model and r['mode']=='shared'],
                'P6_segments',model+' segments − pixels'))
    if 'P5_MPPI' in cases:
        pool=[r for r in cases['P5'] if r['group'] not in ('G4','G9')]+cases['P5_MPPI']
        comparisons.extend(compare_sets(pool,'P5_seeded'))
        for mode in ('shared','fixed','native'):
            for g in ('G4','G9'):
                rows=[r for r in pool if r['mode']==mode and r['group']==g]
                assert len(rows)==450
                assert all(len({r['seed'] for r in values})==30 for values in by(rows,'map_id','route').values())
    if 'P4_recovery' in cases:
        for g in BASE[:4]:
            for s in ('S2','S3'):
                a=[r for r in cases['P4_recovery'] if r['arm']==g+'_'+s+'_guard']
                b=[r for r in cases['P4_control'] if r['arm']==g+'_'+s]
                comparisons.extend(delta(a,b,'P4_recovery',f'{g} {s} guard − original'))
    if 'P10' in cases:
        frozen=json.loads((ROOT/'freeze.json').read_text())
        assert {(r['map_id'],r['seed'],r['group']) for r in cases['P10']}==set(map(tuple,frozen['schedule']))
        export(folder,'holdout_by_map',[r for r in counts if r['stage']=='P10'])
    for filename,rows in [('counts_and_means',counts),('descriptive',metrics),('paired',comparisons),
                          ('failures',failures),('inventory',inventory)]:
        export(folder,filename,rows)
    summary_optimization(folder,stages)
    print('stages',len(stages),'run count',sum(r['scheduled'] for r in inventory),'descriptives',len(metrics),'contrasts',len(comparisons))
if __name__=='__main__':
    build(sys.argv[1],sys.argv[2:] or BATCHES)
