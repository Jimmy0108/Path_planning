"""Compare paired development missions. Output SI except explicitly scaled columns."""
from report11 import calc,ci,ROOT,normalize,write_rows,xl,Font,PatternFill,get_column_letter
from tune11 import cost
from collections import defaultdict,Counter
from pathlib import Path
import csv,json,numpy as np
p=ROOT/'Model11'
out=Path('reports/model11');out.mkdir(exist_ok=True)
selection=json.load(open(p/'design.json'))
cases=defaultdict(lambda:defaultdict(dict))
rows=[];results=[];pairs=[]
measures='distance_m navigation_time_s raw_rmse_cm global_ref_cm start_peak_cm final_yaw_deg clearance_lower_m jerk_rms_mps3 callback_p95_ms compute_mean_ms resource_ms J'.split()
for r in map(json.loads,open(p/'ledger.jsonl')):
 if r['experiment'] not in ('ideal','stress'):continue
 g=r['variant'];m=r['map_id'];phase=r['experiment']
 assert r['seed'] in range(6300,6331)
 cfg=json.load(open(ROOT/r['run_id']/'run_config.json'))['settings']['algorithm_override']
 assert cfg==dict(selection['models'][g],architecture=r['group'])
 if r['ticks']:
  calc(r)
  r['resource_ms']=r['planning_ms']+r['smooth_ms']+r['ticks']*r['callback_mean_ms']
  if r['feasible']:r['J']=cost(r)
 key=(m,r['route'],r['seed'])
 for code in [phase]+([phase+'_'+m] if phase=='stress' else []):cases[code][g][key]=r
 rows.append({k:r.get(k) for k in ['run_id','variant','success','feasible','infeasibility','collision_count','monitor_count',*measures]})
assert len(rows)==375
for code,models in cases.items():
 for g,rec in sorted(models.items()):
  assert set(rec)==set(models['G6'])
  a=list(rec.values());ok=[r for r in a if r['feasible']]
  results.append(dict(stage=code,model=g,n=len(a),arrived=sum(t['success'] for t in a),valid=len(ok),collision=sum(t.get('collision_count',0) for t in a),failures=str(Counter(t['infeasibility'] for t in a if not t['feasible'])),**{k:np.mean([t[k] for t in ok]) if ok else None for k in measures}))
 for variant in ['G11_tuned_guard','G11_soft_guard']:
  for g in ('G6','G11_base','G6_guard'):
   for k in ['feasible',*measures]:
    v=[];blocks=[]
    for key,r in models[variant].items():
     t=models[g][key]
     if k=='feasible' or (r['feasible'] and t['feasible']):
      v.append(float(r[k])-float(t[k]));blocks.append(key[0] if code=='ideal' else key[2])
    if v:
     lo,hi=ci(v,blocks)
     pairs.append(dict(stage=code,comparison=variant+' − '+g,metric=k,n=len(v),difference=np.mean(v),low=lo,high=hi))
b=xl.Workbook();b.remove(b.active)
for name,rr in [('results',results),('paired',pairs),('runs',rows),('search',list(csv.DictReader(open(ROOT/'Tune11'/'candidates.csv',encoding='utf-8-sig')))),('settings',[dict(model=k,params=json.dumps(v)) for k,v in selection['models'].items()])]:
 rr=normalize(rr)
 for row in rr:row.update(evidence='Proposed',level='Kinematic Simulation')
 write_rows(out/(name+'.csv'),rr)
 sh=b.create_sheet(name);sh.append(list(rr[0]))
 for row in rr:sh.append(list(row.values()))
 sh.freeze_panes='C2';sh.auto_filter.ref=sh.dimensions
 for j,c in enumerate(sh[1],1):
  c.font=Font(color='FFFFFF',bold=True);c.fill=PatternFill('solid',fgColor='13495C')
  sh.column_dimensions[get_column_letter(j)].width=52 if c.value in ('run_id','params','failures') else max(18,len(c.value)+3)
 for line in list(sh.rows)[1:]:
  for c in line:
   if isinstance(c.value,float):c.number_format='0.0000'
b.save(out/'comparison.xlsx')
assert xl.load_workbook(out/'comparison.xlsx',read_only=True)['runs'].max_row==376
for r in results:print(*(round(v,4) if isinstance(v,float) else v for v in r.values()))
