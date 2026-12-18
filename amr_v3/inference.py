"""Descriptive and paired inference for v3. SI, radians and labelled milliseconds."""
from pathlib import Path
from collections import defaultdict,Counter
from itertools import combinations
from functools import lru_cache
import math,json,csv
import numpy as np
from storage import ROOT,normalize,digest
from baseline import write_rows,BASE
from plugins import GROUPS
from designs import BUD
N_BOOT=BUD['bootstrap_n']
METRICS=('length_m raw_length_m adapted_length_m curvature_peak_per_m turn_total_rad clearance_lower_m '
'clearance_sampled_m reference_clearance_lower_m raw_clearance_lower_m planning_ms expanded heuristic_expanded '
'planner_setup_ms edt_ms skeleton_ms validation_ms smooth_ms navigation_time_s elapsed_s distance_m cte_rmse_m '
'cte_p95_m yaw_rmse_rad terminal_error_m terminal_error_rad velocity_rmse_mps yaw_rate_rmse_radps '
'accel_rms_mps2 alpha_rms_radps2 jerk_rms_mps3 angular_jerk_rms_radps3 accel_peak_mps2 alpha_peak_radps2 '
'jerk_peak_mps3 angular_jerk_peak_radps3 wheel_peak_radps wheel_accel_peak_radps2 compute_mean_ms '
'compute_p50_ms compute_p95_ms compute_p99_ms callback_mean_ms callback_p50_ms callback_p95_ms callback_p99_ms '
'deadline_misses miss_fraction memory_mean_MiB memory_peak_MiB cpu_process_mean_pct cpu_process_peak_pct '
'solver_limit_count solver_iterations_mean solver_residual_max dynamic_lower_m dynamic_sampled_m ttc_min_s '
'switch_ms signal_to_switch_s door_wait_s yield_s dock_s clearance_violation_s dropout_ticks controller_calls').split()
PAIRED=('success','feasible','length_m','clearance_lower_m','navigation_time_s','cte_rmse_m','yaw_rmse_rad',
        'jerk_rms_mps3','compute_p95_ms','callback_p95_ms','dynamic_lower_m','yield_s')
def read(stage):
    """Read the completed ledger. Offline stages are also kept in per-run JSON."""
    folder=ROOT/stage
    with (folder/'summary.csv').open(encoding='utf-8-sig') as f:index=list(csv.DictReader(f))
    if (folder/'ledger.jsonl').exists():
        with (folder/'ledger.jsonl').open() as f:rows=[json.loads(line) for line in f]
    else:rows=[json.loads((ROOT/t['run_id']/'metrics.json').read_text()) for t in index]
    assert [r['run_id'] for r in rows]==[r['run_id'] for r in index]
    assert len(rows)==len({r['run_id'] for r in rows})
    return rows
def by(rows,*keys):
    """Partition by exact record fields."""
    out=defaultdict(list)
    for r in rows:out[tuple(r.get(k) for k in keys)].append(r)
    return out
def wilson(k,n):
    """Wilson 95% confidence interval for a proportion."""
    if not n:return None,None
    z=1.959963984540054;p=k/n
    d=1+z*z/n;c=(p+z*z/(2*n))/d
    radius=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/d
    return (0. if k==0 else c-radius,1. if k==n else c+radius)
@lru_cache(maxsize=128)
def samples(n):
    """Common bootstrap indices by sample size to make reruns deterministic."""
    return np.random.default_rng(4211+int(n)).integers(n,size=(N_BOOT,n),dtype=np.int32)
def describe(v,clusters=None):
    """Mean, SD, median, IQR, percentiles and percentile bootstrap mean CI, clustered if specified."""
    a=np.asarray(v,float);n=len(a)
    if not n:return {'n':0,'mean':None,'low':None,'high':None,'n_clusters':0}
    assert np.isfinite(a).all()
    q1,med,q3,p95,p99=np.quantile(a,[.25,.5,.75,.95,.99])
    if clusters is not None:
        labs,idx=np.unique(clusters,return_inverse=True)
        sums=np.bincount(idx,weights=a);counts=np.bincount(idx);b=len(labs)
    else:sums=a;counts=np.ones(n);b=n
    low=high=None
    if b>=2:
        ix=samples(b)
        means=sums[ix].sum(axis=1)/counts[ix].sum(axis=1)
        low,high=np.quantile(means,[.025,.975])
    return dict(n=n,n_clusters=b,mean=float(a.mean()),sd=float(a.std(ddof=1)) if n>=2 else None,
        median=med,iqr=q3-q1,p95=p95,p99=p99,low=low,high=high)
def count_summary(rows):
    """All tasks in denominators. Strict literal has no executable prediction task."""
    defined=[r for r in rows if r.get('failure_reason')!='Eq34_omega_N_undefined']
    n=len(defined);k=sum(r['success'] for r in defined)
    sim=[r for r in rows if r.get('ticks',0)>0]
    low,high=wilson(k,n)
    total_ticks=sum(r['ticks'] for r in sim);miss=sum(r['deadline_misses'] for r in sim)
    return dict(scheduled=len(rows),n=n,executed=len(sim),successes=k,success_rate=k/n if n else None,
         wilson_low=low,wilson_high=high,feasible=sum(bool(r.get('feasible')) for r in defined) if sim else None,
         upstream_failures=sum(not r.get('plan_success',True) for r in rows),
         fallbacks=sum(bool(r.get('fallback')) for r in rows),
         fallback_success=sum(bool(r.get('fallback')) and r['success'] for r in rows),
         direct_success=sum(not r.get('fallback',False) and r['success'] for r in rows),
         collisions=sum(t['collision_count'] for t in sim) if sim else None,
         interventions=sum(t['monitor_count'] for t in sim) if sim else None,
         clearance_breaches=sum(t['clearance_violation_s']>0 for t in sim) if sim else None,
         total_ticks=total_ticks,deadline_misses=miss if sim else None,miss_rate=miss/total_ticks if total_ticks else None,
         failures=json.dumps(dict(Counter(r['failure_reason'] for r in rows if not r['success'])),ensure_ascii=False))
def condition(r):
    """One label for an experimental arm. Never pool incompatible controller modes."""
    stage=r['stage']
    if stage=='P2':return r['group']
    if stage in ['P3','P3_control']:return r['variant']
    if stage in ('P4','P4_control','P4_recovery'):return r['group']+'_'+r['smoother']
    if stage in ('P5','P5_MPPI'):return r['mode']+'_'+r['group']
    if stage=='P3_LHS':return r['map_id']+'_'+r['variant']
    if stage=='P6_PID':return r['variant']
    if stage in ('P6','P6_segments'):return r['mode']+'_'+r['model']
    if stage in ('P7','P8'):return r['map_id']+'_'+r['variant']+'_'+r['group']
    if stage=='P10':return r['map_id']+'_'+r['group']
    raise ValueError(stage)
def summarized(rows,label):
    """Summaries by phase and arm. Include failed partial trajectories as separate populations."""
    counts=[];metrics=[]
    for key,part in sorted(by(rows,'arm').items()):
        a=part[0]
        stem=dict(stage=label,arm=key[0],group=a['group'],evidence='/'.join(sorted({r['evidence'] for r in part})),
                  level='/'.join(sorted({r['level'] for r in part})))
        ct=count_summary(part)
        for pop,rr,fields in [
            ('success',[r for r in part if r['success']],METRICS),
            ('all_executed',[r for r in part if r.get('ticks')],('elapsed_s','clearance_lower_m','dynamic_lower_m','ttc_min_s',
                 'compute_p95_ms','callback_p99_ms','miss_fraction','cte_rmse_m','yaw_rmse_rad','terminal_error_m','terminal_error_rad','door_wait_s')),
            ('all_plans',part,('planning_ms','expanded','planner_setup_ms','heuristic_expanded'))]:
            if not rr:continue
            if pop=='all_plans' and label not in ('P2','P3','P2_negative'):continue
            if label.startswith('P5') or label.startswith('P7') or label=='P8' or label=='P10':
                fields=[k for k in fields if k not in ('planning_ms','expanded','planner_setup_ms','heuristic_expanded',
                          'edt_ms','skeleton_ms','validation_ms','smooth_ms')]
            for f in fields:
                valid=[r for r in rr if r.get(f) is not None]
                if not valid:continue
                cluster=None
                if label in ('P2','P3','P3_control','P4','P4_control','P4_recovery','P5','P5_MPPI','P6','P6_segments','P6_PID'):
                    cluster=[r['map_id'] for r in valid]
                m=describe([r[f] for r in valid],cluster)
                metrics.append(dict(**stem,population=pop,metric=f,**m))
                if pop=='success':ct[f]=m['mean']
                if pop=='all_plans' and f=='planning_ms':
                    ct['planner_p50_ms']=m['median'];ct['planner_p95_ms']=m['p95'];ct['planner_p99_ms']=m['p99']
        counts.append(dict(**stem,**ct))
    return counts,metrics

def delta(rows1,rows2,label,contrast,fields=PAIRED):
    """A minus B. Pair within world, start/goal and seed. Reuse single deterministic anchors."""
    a=by(rows1,'map_id','route');b=by(rows2,'map_id','route')
    pairs=[]
    for w in sorted(a.keys()&b.keys()):
        x={r['seed']:r for r in a[w]};y={r['seed']:r for r in b[w]}
        assert len(x)==len(a[w]) and len(y)==len(b[w]),(label,contrast,w)
        if len(x)==1 and len(y)>1:x={k:a[w][0] for k in y}
        if len(y)==1 and len(x)>1:y={k:b[w][0] for k in x}
        assert set(x)==set(y),(label,contrast,w)
        pairs.extend((x[k],y[k]) for k in sorted(x))
    if not pairs:return []
    out=[]
    for k in fields:
        rec=[(x,y) for x,y in pairs if x.get(k) is not None and y.get(k) is not None and
             (k in ('success','feasible','planning_ms') or (x['success'] and y['success']))]
        if not rec:continue
        vv=[(int(x[k]) if isinstance(x[k],bool) else x[k])-(int(y[k]) if isinstance(y[k],bool) else y[k]) for x,y in rec]
        cluster=[x['map_id'] for x,y in rec] if label not in ('P7','P8','P10','P3_LHS') else None
        stat=describe(vv,cluster)
        out.append(dict(stage=label,comparison=contrast,metric=k,pairs_available=len(pairs),
                    evidence='Proposed',level='Kinematic Simulation' if any(y.get('ticks') or x.get('ticks') for x,y in pairs) else 'Offline',**stat))
    return out
def factorial(rows,stage):
    """2x2 within-route average main effects and departure from additivity."""
    out=[]
    for name,coeff in [('DF main',[-.5,.5,-.5,.5]),('skeleton main',[-.5,-.5,.5,.5]),('DF × skeleton',[1,-1,-1,1])]:
        for k in ('length_m','clearance_lower_m','planning_ms','navigation_time_s','cte_rmse_m','jerk_rms_mps3'):
            if stage=='P3_control' and k in ('length_m','planning_ms'):continue
            v=[];clusters=[]
            for (mid,i),items in by(rows,'map_id','route').items():
                assert sorted(r['variant'] for r in items)==['V0','V1','V2','V3']
                ordered=sorted(items,key=lambda r:r['variant'])
                if all(r['success'] and r.get(k) is not None for r in ordered):
                    v.append(np.dot(coeff,[r[k] for r in ordered]));clusters.append(mid)
            if v:out.append(dict(stage=stage,comparison=name,metric=k,pairs_available=15,evidence='Proposed',
                       level=rows[0]['level'],**describe(v,clusters)))
    return out

AB=[('G3','G2'),('G4','G2'),('G4','G3'),('G9','G8')]
GLOBAL=[(a,b) for b,a in combinations(['G2','G5','G6','G8'],2)]
def compare_sets(r,stage):
    """Pre-specified experimental contrasts, no significance threshold or selective reporting."""
    arms={k[0]:v for k,v in by(r,'arm').items()};out=[]
    def pair(a,b,fields=PAIRED):
        if a in arms and b in arms:out.extend(delta(arms[a],arms[b],stage,a+' − '+b,fields))
    if stage=='P2':
        for a,b in GLOBAL+[('G7','G2')]:pair(a,b,('success','length_m','clearance_lower_m','planning_ms'))
    if stage in ('P3','P3_control'):
        out.extend(factorial(r,stage))
        for a,b in combinations(('V0','V1','V2','V3'),2):
            pair(b,a,('length_m','planning_ms','clearance_lower_m') if stage=='P3' else PAIRED)
    if stage in ('P4','P4_control'):
        for g in BASE[:4]:
            for a,b in [(1,0),(2,0),(3,0),(2,1),(3,1)]:
                pair(g+f'_S{a}',g+f'_S{b}',PAIRED+('curvature_peak_per_m','smooth_ms'))
    if stage in ('P5','P5_seeded'):
        for mode in ('native','shared','fixed'):
            for a,b in AB+GLOBAL:pair(mode+'_'+a,mode+'_'+b)
        for g in GROUPS:
            pair('shared_'+g,'native_'+g);pair('fixed_'+g,'shared_'+g)
    if stage=='P3_LHS':
        for m in ('M1','M2','M3'):
            for a,b in combinations(range(4),2):pair(f'{m}_V{b}',f'{m}_V{a}')
    if stage=='P6_PID':
        for a,b in [('PI','P'),('PID','PI'),('PID','P')]:pair(a,b,PAIRED+('velocity_rmse_mps',))
    if stage in ('P6','P6_segments'):
        pair('shared_corrected','shared_literal_omegaN0');pair('shared_corrected_delta','shared_corrected')
        pair('shared_corrected_delta','native_corrected_delta')
    if stage=='P7':
        for mid in ('M2','M4'):
            for g in GROUPS:
                for level in ('lag','noise','delay','drop','slip','all'):
                    pair(f'{mid}_{level}_{g}',f'{mid}_ideal_{g}')
    if stage=='P8':
        for mid in ('M6','Crowd'):
            for g in GROUPS:pair(f'{mid}_yield_{g}',f'{mid}_reactive_{g}')
    if stage=='P10':
        # Frozen, tuned comparisons are end-to-end architecture contrasts.
        for mid in ('H1','H2'):
            for g in GROUPS:
                if g!='G5':pair(mid+'_'+g,mid+'_G5')
            pair(mid+'_G9',mid+'_G8')
    return out
