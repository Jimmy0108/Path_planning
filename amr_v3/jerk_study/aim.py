"""Tighter aiming under the selected pilot filters. Units SI and rad; no map-specific gains."""
import json
import numpy as np
from scipy.stats import qmc
from campaign import batch,opt,ROOT,augment,dump,utc,digest,full
from baseline import write_rows
from refine import same_filter,as_rpp
from configure import select
original=json.load(open(ROOT/'MotionPilot/selection.json'))['cfg']
bounds={'approach_v':(.216,.284),'approach_k':(1.77,2.22),'offset_m':(.000,.015),'park_m':(.022,.039)}
cases={'before':original}
for i,x in enumerate(qmc.LatinHypercube(len(bounds),seed=32284).random(30)):
    cases[f'dock{i:02d}']=dict(original,**{k:a+float(t)*(b-a) for (k,(a,b)),t in zip(bounds.items(),x)})
rule='All 9 missions feasible; mean global RMSE <=0.003 m, worst <=0.006 m. Linear jerk <=1.05x pre-dock pilot. Mean time <=pre+0.25s. Select lowest mean terminal position error. Retain pilot if the gates fail.'
def choose():
    """Read development rows and select the most accurate admissible dock, SI."""
    rows=[augment(r) for r in map(json.loads,open(ROOT/'Aim/ledger.jsonl'))]
    records=[]
    for name,cfg in cases.items():
        a=[r for r in rows if r['variant']==name]
        assert len(a)==9
        ok=[r for r in a if r['feasible']]
        if not ok:continue
        agg={k:np.mean([r[k] for r in ok]) for k in ['cte_rmse_m','jerk_rms_mps3','angular_jerk_rms_radps3','terminal_error_m','terminal_error_rad','navigation_time_s','J']}
        worst=max(r['cte_rmse_m'] for r in ok)
        if name=='before':
            cap_j=agg['jerk_rms_mps3']*1.05;cap_t=agg['navigation_time_s']+.25
        eligible=len(ok)==len(a) and agg['cte_rmse_m']<=.003 and worst<=.006 and agg['jerk_rms_mps3']<=cap_j and agg['navigation_time_s']<=cap_t
        records.append(dict(name=name,n=len(ok),eligible=eligible,worst_cte_m=worst,**agg,**cfg))
    valid=[r for r in records if r['eligible']]
    winner=min(valid,key=lambda r:(r['terminal_error_m'],r['J']))['name'] if valid else 'before'
    write_rows(ROOT/'Aim'/'selection.csv',records)
    dump(ROOT/'Aim'/'selection.json',dict(rule=rule,utc=utc(),name=winner,cfg=cases[winner],eligible=len(valid)))
    print('SELECTED',winner,len(valid))
    settings=select()
    settings['aim_hash']=digest((ROOT/'Aim'/'selection.json').read_bytes())
    for g in ('G6J','G8J','G11J'):
        settings['fixed'][g].update({k:cases[winner][k] for k in bounds})
    dump('configs/challenge.json',settings)
if __name__=='__main__':
    batch('Aim',{name:('G11',cfg) for name,cfg in cases.items()},
        [('lag',opt['train'],[6580],['lag'],'base'),('stress',opt['train'],[6581,6582],full,'base')],
        dict(rule=rule,bounds=bounds,seed=32284,level='Kinematic Simulation',evidence='Proposed'))
    choose()
