"""Proposed. Preset choices for smooth speed and steering, development maps only."""
from campaign import batch,full,opt,ROOT,augment,dump,utc,digest
from baseline import write_rows
from refine import e
from scipy.stats import qmc
import json,numpy as np
# Unit-labelled kinematic controller bounds. No changes to plant or simulator.
bounds=dict(jv=(1.25,2.05),gv=(4.1,5.6),av=(.52,.65),gw=(6.,8.),jw=(14.,22.),
            approach_k=(1.82,2.34),approach_v=(.25,.30),filter_s=(.06,.21),
            heading_gain=(.063,.14),align=(.08,.22),guide_gain=(.52,1.))
base=dict(e,window_m=1.22,offset_m=.016,park_m=.040,inner_yaw=.005,
          long_gain=.23,pos_gain=.081,N=11,Q_theta=9.,S=.15,aw=1.85)
candidates={'control':e}
for i,x in enumerate(qmc.LatinHypercube(len(bounds),seed=1193).random(30)):
    candidates[f'pilot{i:02d}']=dict(base,**{k:l+float(v)*(h-l) for (k,(l,h)),v in zip(bounds.items(),x)})
rule='All 9 missions feasible. Mean tracking RMSE <=0.003 m, worst <=0.006 m. Mean final position error <=0.022 m. Lowest mean linear jerk, then common J. No test set selection.'
def select():
    """Select a downstream design on the three training routes under pilot disturbances."""
    rows=[augment(r) for r in map(json.loads,open(ROOT/'MotionPilot/ledger.jsonl'))]
    results=[]
    for name,cfg in candidates.items():
        a=[r for r in rows if r['variant']==name]
        assert len(a)==9 and len(set((r['map_id'],r['seed']) for r in a))==9
        ok=[r for r in a if r['feasible']]
        if not ok:continue
        agg={k:np.mean([r[k] for r in ok]) for k in ['cte_rmse_m','jerk_rms_mps3','angular_jerk_rms_radps3','terminal_error_m','navigation_time_s','J']}
        worst=max(r['cte_rmse_m'] for r in ok)
        eligible=len(ok)==len(a) and agg['cte_rmse_m']<=.003 and worst<=.006 and agg['terminal_error_m']<=.022
        results.append(dict(name=name,n=len(ok),eligible=eligible,worst_cte_m=worst,**agg,**cfg))
    valid=[r for r in results if r['eligible']]
    assert valid
    winner=min(valid,key=lambda r:(r['jerk_rms_mps3'],r['J']))['name']
    write_rows(ROOT/'MotionPilot'/'selection.csv',results)
    dump(ROOT/'MotionPilot'/'selection.json',dict(rule=rule,utc=utc(),name=winner,cfg=candidates[winner],eligible=len(valid)))
    print('SELECTED',winner,candidates[winner],len(valid))
if __name__=='__main__':
    batch('MotionPilot',{name:('G11',cfg) for name,cfg in candidates.items()},
      [('lag',opt['train'],[6430],['lag'],'base'),('stress',opt['train'],[6431,6432],full,'base')],
      dict(rule=rule,bounds=bounds,seed=1193,level='Kinematic Simulation',evidence='Proposed'))
    select()
