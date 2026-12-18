"""Paired simulation results in SI, cm, degrees and ms."""
from campaign import *
from baseline import write_rows
import openpyxl as xl
from openpyxl.styles import Font,PatternFill
from openpyxl.utils import get_column_letter
metrics='jerk_rms_mps3 angular_jerk_rms_radps3 global_cm position_cm yaw_deg distance_m length_m navigation_time_s clearance_lower_m planning_ms callback_p95_ms resource_ms J'.split()
def summarize(stage):
    """Report means on feasible trials, paired differences by seed or ideal map."""
    folder=ROOT/stage
    rr=[augment(r) for r in map(json.loads,open(folder/'ledger.jsonl'))]
    assert len(rr)=={'Precision':375,'PairedPilot':450,'Confirm':5529,'Dynamic':984}[stage]
    cases=defaultdict(lambda:defaultdict(dict))
    for r in rr:
        key=(r['map_id'],r['route'],r['seed'])
        for phase in [r['experiment'],r['experiment']+'_'+r['map_id']]:
            a=cases[phase][r['variant']]
            assert key not in a
            a[key]=r
    totals=[];pairs=[];stats=[]
    for phase,models in cases.items():
        a=models['G11J']
        for name,b in models.items():
            assert a.keys()==b.keys()
            v=list(b.values());ok=[r for r in v if r['feasible']]
            n=len(v);p=len(ok)/n;z=1.96
            ctr=(p+z*z/(2*n))/(1+z*z/n);rad=z*np.sqrt(p*(1-p)/n+z*z/(4*n*n))/(1+z*z/n)
            meta=dict(phase=phase,variant=name,evidence='Proposed',level='Kinematic Simulation')
            t=dict(**meta,n=n,arrived=sum(r['success'] for r in v),valid=len(ok),collisions=sum(r.get('collision_count',0) for r in v),stops=sum(r.get('monitor_count',0) for r in v),misses=sum(r.get('deadline_misses',0) for r in v),failures=str(dict(Counter(r['infeasibility'] for r in v if not r['feasible']))))
            if len(set(i[0] for i in b))==1 and not phase.startswith('ideal'):t.update(Wilson_low=ctr-rad,Wilson_high=ctr+rad)
            for m in metrics:
                x=np.array([r[m] for r in ok])
                if len(x):
                    t[m]=float(x.mean())
                    stats.append(dict(**meta,metric=m,n=len(x),mean=t[m],sd=float(x.std(ddof=1)) if len(x)>1 else None,median=float(np.median(x)),iqr=float(np.ptp(np.percentile(x,[25,75])))))
            totals.append(t)
            if name=='G11J':continue
            for m in ['feasible']+metrics:
                ids=[i for i in a if m=='feasible' or a[i]['feasible'] and b[i]['feasible']]
                if not ids:continue
                x,y=np.array([[a[i][m],b[i][m]] for i in ids],float).T
                d=x-y
                blocks=np.unique([i[0] if phase.startswith('ideal') else i[2] for i in ids],return_inverse=True)[1]
                k=max(blocks)+1;lo=hi=None
                if k>1 and m!='planning_ms':
                    weights=np.random.default_rng(171).multinomial(k,np.full(k,1/k),size=2000)
                    ci=(weights@np.bincount(blocks,weights=d))/(weights@np.bincount(blocks))
                    lo,hi=map(float,np.quantile(ci,[.025,.975]))
                pairs.append(dict(**meta,metric=m,n=len(ids),G11J=float(x.mean()),other=float(y.mean()),delta=float(d.mean()),low95=lo,high95=hi,lower=int(sum(d<0)),equal=int(sum(d==0)),higher=int(sum(d>0))))
    out=Path('reports')/stage;out.mkdir(exist_ok=True)
    wb=xl.Workbook();wb.remove(wb.active)
    for label,data in [('summary',totals),('paired',pairs),('stats',stats),('runs',[{k:r.get(k) for k in ['run_id','variant','map_id','seed','feasible','infeasibility','collision_count','monitor_count','evidence','level',*metrics]} for r in rr])]:
        write_rows(out/(label+'.csv'),data)
        sh=wb.create_sheet(label);keys=list(dict.fromkeys(k for r in data for k in r));sh.append(keys)
        for r in data:sh.append([r.get(k) for k in keys])
        sh.freeze_panes='C2';sh.auto_filter.ref=sh.dimensions
        for j,c in enumerate(sh[1],1):
            c.fill=PatternFill('solid',fgColor='12475A');c.font=Font(color='FFFFFF',bold=True)
            sh.column_dimensions[get_column_letter(j)].width=52 if c.value in ['run_id','failures'] else max(18,len(c.value)+3)
        for row in sh.iter_rows(min_row=2):
            for c in row:
                if isinstance(c.value,float):c.number_format='0.0000'
    path=out/'comparison.xlsx';wb.save(path)
    assert xl.load_workbook(path,read_only=True)['runs'].max_row==len(rr)+1
    print(stage,len(rr),len(pairs))
for arg in sys.argv[1:]:summarize(arg)
