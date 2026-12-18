"""P2-P4 deterministic global and smoothing comparisons, m, rad, ms."""
import sys,time,csv,json
from pathlib import Path
from plugins import P,GROUPS
from planning import World,Planners,Plan
from storage import begin,finish,ROOT,dump,snapshot,plot_route,save_path,normalize,digest
import numpy as np
ROUTES=[(f'M{m}',i) for m in range(1,6) for i in (1,2,3)]
BASE=['G2','G5','G6','G8','G1','G7']
VARIANTS={f'V{i}':{'lambda_D':float(P['lambda_D']) if i&1 else 0.,
                  'lambda_S':float(P['lambda_S']) if i&2 else 0.} for i in range(4)}
def write_rows(path,rows):
    """Export SI/rad records with missing values blank; keep the JSON originals."""
    with Path(path).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader();w.writerows(rows)
def prior(stage,run):
    """Load validated plan samples m, m, rad and the exact planner settings."""
    base=ROOT/stage/run
    cfg=json.loads((base/'run_config.json').read_text())['settings']['plan']
    met=json.loads((base/'metrics.json').read_text())
    def read(name):
        return np.loadtxt(base/name,delimiter=',',skiprows=1,ndmin=2).reshape(-1,3) if met['raw_length_m'] is not None else np.empty((0,3))
    keys=['planner','plan_key','planning_ms','planner_setup_ms','validation_ms','edt_ms','skeleton_ms','raw_length_m',
          'adapted_length_m','raw_clearance_lower_m','raw_clearance_sampled_m','expanded','heuristic_expanded',
          'start_offset_m','goal_offset_m','plan_success','plan_failure','raw_hash','interface_mismatch']
    return Plan(read('path_raw.csv'),read('path_adapted.csv'),{k:met[k] for k in keys},cfg)
def record_plan(stage,sha,w,group,variant,plan,smoother=None):
    """Save validated path, metadata and elapsed time. Return flat metrics."""
    name=f'{w.id}_{w.idx}_{variant}'
    settings=dict(plan=plan.settings,smoother=smoother or 'S0',variant=variant)
    folder,row=begin(stage,name,sha,w,stage,group,settings,evidence='Reproduced' if group=='G7' else 'Proposed')
    row.update(plan.info,variant=variant)
    row.update(success=row['plan_success'],failure_reason=row['plan_failure'])
    save_path(folder/'path_raw.csv',plan.raw)
    save_path(folder/'path_adapted.csv',plan.path)
    final=plan.path
    if smoother:
        from smoothing import smooth
        final,info,details=smooth(w,plan,smoother)
        row.update(info);dump(folder/'smoothing.json',details)
    else:
        row.update(length_m=row['adapted_length_m'],clearance_lower_m=row['raw_clearance_lower_m'],
                   clearance_sampled_m=row['raw_clearance_sampled_m'])
    if not row['success']:final=np.empty((0,3))
    save_path(folder/'path_final.csv',final)
    plot_route(folder/'route.svg',w,[plan.raw,final])
    return finish(folder,row)
def main(stage):
    """Create an immutable global or smoother result set, one case per fixed pair."""
    sha=snapshot(stage); rows=[]
    if stage=='P4':
        for name,i in ROUTES:
            w=World(name,i)
            for g in BASE[:4]:
                plan=prior('P2',f'{name}_{i}_{g}')
                for s in ('S0','S1','S2','S3'):
                    rows.append(record_plan(stage,sha,w,g,g+'_'+s,plan,s))
    else:
        work=[]
        for name,i in ROUTES+[('Block',1)]:
            w=World(name,i)
            if stage=='P2':
                for group in BASE:
                    work.append((w,group,group,GROUPS[group][0],{}))
            elif stage=='P3':
                if name!='Block':
                    for variant,adj in VARIANTS.items():work.append((w,'G8',variant,'Hybrid',adj))
            else:raise ValueError(stage)
        lab=Planners(ROOT/stage/'_plans')
        try:
            if stage=='P2':
                for m in ['Smac2D','SmacHybrid','NavFn']:lab.plan(World('Test'),m)
            lab.prepare([(w,m,adj) for w,g,v,m,adj in work])
            for w,g,v,m,adj in work:
                r=record_plan(stage,sha,w,g,v,lab.plan(w,m,adj))
                rows.append(r)
                print(r['run_id'],r['success'],r['failure_reason'],r['length_m'],flush=True)
        finally:lab.close()
    write_rows(ROOT/stage/'summary.csv',rows)
    print('total',len(rows),'success',sum(r['success'] for r in rows))
if __name__=='__main__':main(sys.argv[1])
