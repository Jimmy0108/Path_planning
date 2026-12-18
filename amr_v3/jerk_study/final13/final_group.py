"""Frozen G13 supplement. Kinematic Simulation only, SI, rad."""
from campaign import *
from storage import sources
from baseline import write_rows
import csv
parent=Path('../results')
def run(stage):
    """Use identical seed-map-condition tuples, frozen G11J weights, no extra search."""
    f=json.load(open(parent/'freeze.json'))
    assert json.load(open(parent/stage/'completed.json'))['freeze_hash']==digest(f)
    model=f['selected']['G11J'][1]
    lab=Lab('G13'+stage)
    jobs=[j for j in f['schedule'][stage] if j[2]=='G11J']
    dump(ROOT/lab.stage/'design.json',dict(source_hash=digest(f),settings=model,jobs=jobs))
    try:
        lab.p.prepare([(World(m,i),'Hybrid',model) for m in sorted(set(j[0] for j in jobs)) for i in ([2,3] if m=='Door' else [1])])
        for m,seed,_,phase,sc,ef in jobs:
            lab.case(f'{phase}_{m}_{seed}_G13',phase,World(m),'G13',seed=seed,effects=ef,scenario=sc,adj=model,extra=dict(variant='G13',freeze_hash=digest(f)))
    finally:lab.close()
    assert len(lab.rows)==len(jobs)
    report(lab.rows)
def tables():
    """Paired feasibility, safety, tracking and effort by map, simulation means."""
    import openpyxl as xl
    book=xl.Workbook();book.remove(book.active)
    totals=[];pairs=[];runs=[]
    for stage in ['Confirm','Dynamic']:
        groups=defaultdict(lambda:defaultdict(dict))
        for root in [parent/stage,ROOT/('G13'+stage)]:
            for row in map(json.loads,open(root/'ledger.jsonl')):
                r=augment(row);g=r['variant']
                groups[r['experiment'],r['map_id']][g][r['seed']]=r
                runs.append({k:r.get(k) for k in 'run_id variant experiment seed feasible infeasibility navigation_time_s jerk_rms_mps3 global_cm clearance_lower_m detours yield_s J'.split()})
        for (phase,m),models in groups.items():
            a=models['G13']
            for seed,t in a.items():
                base=models['G11J'][seed]
                assert t['reference_hash']==base['reference_hash']
                if stage=='Confirm' and t['ticks']:assert abs(t['distance_m']-base['distance_m'])<1e-9
            for g,b in models.items():
                assert a.keys()==b.keys()
                rr=list(b.values());ok=[r for r in rr if r['feasible']]
                meta=dict(phase=phase,map=m,variant=g,evidence='Proposed',level='Kinematic Simulation')
                fields='navigation_time_s distance_m global_cm jerk_rms_mps3 angular_jerk_rms_radps3 clearance_lower_m position_cm yaw_deg yield_s resource_ms J'.split()
                totals.append(dict(**meta,n=len(rr),valid=len(ok),arrived=sum(t['success'] for t in rr),collisions=sum(t.get('collision_count',0) for t in rr),monitor=sum(t.get('monitor_count',0) for t in rr),detours=sum(t.get('detours',0) for t in rr),failures=str(dict(Counter(t['infeasibility'] for t in rr if not t['feasible']))),**{k:np.mean([t[k] for t in ok]) if ok else None for k in fields}))
                if g=='G13':continue
                for k in ['feasible']+fields:
                    x=np.array([float(a[i][k])-float(b[i][k]) for i in a if k=='feasible' or a[i]['feasible'] and b[i]['feasible']])
                    if len(x):
                        lo,hi=np.quantile(np.random.default_rng(13).choice(x,(2000,len(x))).mean(axis=1),[.025,.975]) if len(x)>1 else (None,None)
                        pairs.append(dict(**meta,metric=k,n=len(x),G13_minus_other=x.mean(),lo=lo,hi=hi))
    for name,rr in [('summary',totals),('paired',pairs),('runs',runs)]:
        write_rows('reports/'+name+'.csv',rr)
        sh=book.create_sheet(name);sh.append(list(rr[0]))
        for r in rr:sh.append(list(r.values()))
        sh.freeze_panes='D2';sh.auto_filter.ref=sh.dimensions
        for c in sh[1]:sh.column_dimensions[c.column_letter].width=48 if c.value in ('run_id','failures') else max(17,len(c.value)+2)
    book.save('reports/G13.xlsx')
    assert xl.load_workbook('reports/G13.xlsx',read_only=True)['runs'].max_row==len(runs)+1
if __name__=='__main__':
    for arg in sys.argv[1:]:
        if arg=='tables':tables()
        else:run(arg)
