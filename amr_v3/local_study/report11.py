"""Aggregate SI and degree-labelled diagnostics and paired bootstrap estimates."""
from collections import defaultdict,Counter
from pathlib import Path
import numpy as np,json,csv,sys
import openpyxl as xl
from openpyxl.styles import Font,PatternFill
from openpyxl.utils import get_column_letter
from simulation import IDX
from storage import ROOT,normalize
from baseline import write_rows
from amr_math import Track
from math import degrees
def calc(r):
    """Compute diagnostics on the archived 20 Hz trace, distances in m and angles in degrees."""
    p=ROOT/r['run_id']
    x=np.loadtxt(p/'ticks.csv.gz',delimiter=',',skiprows=1,ndmin=2)
    assert len(x)==r['ticks']>0
    def get(k):return x[:,IDX[k]]
    assert np.isfinite(get('rpp_v_mps')).any()==(r['group'] in ('G11','G6'))
    raw=np.loadtxt(p/'path_raw.csv',delimiter=',',skiprows=1)
    tr=Track(raw[:,:2].tolist())
    raw_dist=np.array([tr.project(q,.13)[4] for q in x[:,1:4]])
    yaw=get('actual_omega')
    first=x[:60,IDX['cte_m']]
    first_heading=np.unwrap(get('theta_rad')[:61])
    goal=json.load(open(p/'run_config.json'))['goal']
    last=np.hypot(get('x_m')-goal[0],get('y_m')-goal[1])<=.32
    r.update(raw_rmse_cm=np.sqrt(np.mean(raw_dist**2))*100,
      global_ref_cm=r['cte_rmse_m']*100,local_cm=100*np.sqrt(np.mean(get('local_cte_m')**2)),
      start_peak_cm=100*first.max(),start_turn_deg=degrees(abs(first_heading-first_heading[0]).max()),
      start_overshoot_deg=max(0,degrees(abs(first_heading-first_heading[0]).max()-abs(get('yaw_error_rad')[0]))),
      final_turn_deg=degrees(np.sum(abs(yaw[last]))*.05) if last.any() else None,
      final_yaw_deg=degrees(r['terminal_error_rad']),total_turn_deg=degrees(np.sum(abs(yaw))*.05))
    return r
def ci(v,blocks):
    """Bootstrap matched differences by map for Ideal and by seed for each random scenario."""
    if len(set(blocks))<2:return (None,None)
    vals=[np.array([x for x,k in zip(v,blocks) if k==b]) for b in sorted(set(blocks))]
    ix=np.random.default_rng(1312).integers(len(vals),size=(2000,len(vals)))
    d=np.array([a.sum() for a in vals])[ix].sum(1)/np.array([a.size for a in vals])[ix].sum(1)
    return np.quantile(d,[.025,.975])
def analyze(stages,dest):
    """Read complete ledgers and export per-run and paired SI results."""
    folder=Path(dest);folder.mkdir(exist_ok=False)
    cases=defaultdict(lambda:defaultdict(dict));runs=[]
    for st in stages:
        rows=list(map(json.loads,open(ROOT/st/'ledger.jsonl')))
        assert len(rows)=={'Ideal':90,'Stress':546,'Events':183}[st]
        for r in rows:
            key=(st,r['map_id'] if st!='Ideal' else 'M1–M5',r['variant'])
            pair=(r['map_id'],r['route'],r['seed'])
            cases[key][r['group']][pair]=calc(r)
            runs.append(r)
    metrics='distance_m navigation_time_s raw_rmse_cm global_ref_cm local_cm clearance_lower_m start_peak_cm start_turn_deg start_overshoot_deg final_turn_deg final_yaw_deg total_turn_deg jerk_rms_mps3 velocity_rmse_mps compute_p95_ms callback_p95_ms controller_total_ms yield_s'.split()
    summary=[];pairs=[];details=[]
    for (stage,m,var),groups in cases.items():
        base=groups['G10'];fields=dict(stage=stage,map=m,variant=var)
        for g,rr in sorted(groups.items()):
            assert set(rr)==set(base)
            assert all(rr[i]['reference_hash']==base[i]['reference_hash'] for i in rr)
            if stage!='Events' and g=='G12':
                assert all(rr[i]['distance_m']==base[i]['distance_m'] for i in rr)
            a=list(rr.values());ok=[r for r in a if r['success']]
            rec=dict(**fields,group=g,n=len(a),arrived=len(ok),feasible=sum(r['feasible'] for r in a),
             collisions=sum(r['collision_count'] for r in a),stops=sum(r['monitor_count'] for r in a),
             detours=sum(r['detours'] for r in a),arrived_detours=sum(r['detours'] for r in ok),
             misses=sum(r['deadline_misses'] for r in a),worst_gap_m=min(r['clearance_lower_m'] for r in a),
             reasons=json.dumps(dict(Counter(r['infeasibility'] for r in a if not r['feasible']))))
            rate=len(ok)/len(a);z=1.959964;n=len(a)
            ctr=(rate+z*z/(2*n))/(1+z*z/n);rad=z*np.sqrt(rate*(1-rate)/n+z*z/(4*n*n))/(1+z*z/n)
            rec.update(success_rate=rate,Wilson_low=max(0.,ctr-rad),Wilson_high=min(1.,ctr+rad))
            for k in metrics:
                v=[r[k] for r in ok if r[k] is not None]
                rec[k]=np.mean(v) if v else None
                if v:
                    details.append(dict(**fields,group=g,metric=k,n=len(v),mean=np.mean(v),sd=np.std(v,ddof=1) if len(v)>1 else None,median=np.median(v),iqr=np.ptp(np.percentile(v,[25,75]))))
            summary.append(rec)
            if g=='G10':continue
            for k in ['success','feasible']+metrics:
                ids=[i for i in rr if k in ('success','feasible') or (rr[i]['success'] and base[i]['success'] and None not in (rr[i][k],base[i][k]))]
                if not ids:continue
                v=[float(rr[i][k])-float(base[i][k]) for i in ids];lo,hi=ci(v,[i[0] if stage=='Ideal' else i[2] for i in ids])
                pairs.append(dict(**fields,comparison=g+' − G10',metric=k,n=len(v),difference=np.mean(v),low95=lo,high95=hi))
    b=xl.Workbook();b.remove(b.active)
    for name,items in [('summary',summary),('paired',pairs),('stats',details),('runs',runs)]:
        out=normalize(items)
        for row in out:
            row.update(evidence='Proposed',level='Kinematic Simulation')
            for k,v in row.items():
                if isinstance(v,(dict,list)):row[k]=json.dumps(v)
        write_rows(folder/(name+'.csv'),out)
        sh=b.create_sheet(name);keys=list(dict.fromkeys(k for row in out for k in row));sh.append(keys)
        for r in out:sh.append([r.get(k) for k in keys])
        sh.freeze_panes='E2';sh.auto_filter.ref=sh.dimensions
        for j,c in enumerate(sh[1],1):
            c.fill=PatternFill('solid',fgColor='12475A');c.font=Font(color='FFFFFF',bold=True)
            sh.column_dimensions[get_column_letter(j)].width=48 if c.value in ['run_id','reasons'] else max(len(c.value)+3,14)
        for line in list(sh.rows)[1:]:
            for c in line:
                if isinstance(c.value,float):c.number_format='0.0000'
    for name in ['anchors','guide']:
        sh=b.create_sheet(name)
        for line in csv.reader(open('reports/'+name+'.csv',encoding='utf-8-sig')):
            def conv(v):
                try:return float(v)
                except ValueError:return v
            sh.append([conv(x) for x in line])
        sh.freeze_panes='C2';sh.auto_filter.ref=sh.dimensions
        for j,c in enumerate(sh[1],1):
            c.font=Font(color='FFFFFF',bold=True);c.fill=PatternFill('solid',fgColor='12475A')
            sh.column_dimensions[get_column_letter(j)].width=100 if name=='guide' and j==2 else 23
    b.save(folder/'G10_G12.xlsx')
    print(len(runs),sum(r['ticks'] for r in runs),len(summary),len(pairs))
if __name__=='__main__':analyze(sys.argv[2:],sys.argv[1])
