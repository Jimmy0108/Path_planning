"""Compare deterministic shared-docking baselines from earlier development trials."""
import numpy as np,json
from pathlib import Path
from baseline import write_rows
rows=[]
for stage in ['../results/P6','../results/P5','results/Ideal']:
 for r in map(json.loads,open(Path(stage)/'ledger.jsonl')):
    if r['mode']!='shared' or r['group'] not in ['G7','G8','G10','G11','G12'] or r['group']=='G7' and r['model']!='corrected_delta':continue
    assert r['success'] and r['effects']=='ideal'
    path=Path(stage).parent/r['run_id']
    cfg=json.load(open(path/'run_config.json'));g=cfg['goal']
    x,y,yaw,cte,w=np.loadtxt(path/'ticks.csv.gz',delimiter=',',skiprows=1,usecols=(1,2,3,17,30)).T
    rows.append(dict(group=r['group'],route=r['map_id']+'_'+str(r['route']),run_id=r['run_id'],hash=r['reference_hash'],
       start_peak_cm=100*max(cte[:60]),first3_turn_deg=np.degrees(abs(w[:60]).sum()*.05),
       final_turn_deg=np.degrees(abs(w[np.hypot(x-g[0],y-g[1])<.32]).sum()*.05),final_error_deg=np.degrees(r['terminal_error_rad']),
       global_ref_cm=100*r['cte_rmse_m'],distance_m=r['distance_m'],time_s=r['navigation_time_s'],gap_m=r['clearance_lower_m'],
       evidence='Proposed',level='Kinematic Simulation'))
assert len(rows)==75
for route in set(r['route'] for r in rows):
 assert len(set(r['hash'] for r in rows if r['route']==route and r['group']!='G7'))==1
write_rows('reports/anchors.csv',rows)
for g in ('G7','G8','G10','G11','G12'):
 print(g,*[round(np.mean([r[k] for r in rows if r['group']==g]),3) for k in list(rows[0])[4:-2]])
