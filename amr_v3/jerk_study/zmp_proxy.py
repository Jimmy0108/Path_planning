"""Proposed offline screening only. Flat floor, constant centred COM, negligible roll/pitch moments."""
import json,sys
from pathlib import Path
import numpy as np
from baseline import write_rows
from collections import defaultdict
def screen(stage):
    """Measured-in-simulation v [m/s], w [rad/s] to normalized offset and body-relative rate [1/s]."""
    by=defaultdict(list);rows=[]
    for r in map(json.loads,open('results/'+stage+'/ledger.jsonl')):
        if not r['feasible'] or r['experiment']=='ideal':continue
        v,w=np.loadtxt(Path('results')/r['run_id']/'ticks.csv.gz',skiprows=1,delimiter=',',usecols=(29,30),unpack=True)
        dt=.05
        ax=np.diff(np.r_[0,v])/dt
        assert abs(np.max(abs(ax))-r['accel_peak_mps2'])<1e-6
        ay=v*w
        z=np.array([-ax,-ay])/9.80665
        speed=np.linalg.norm(np.diff(z,axis=1),axis=0)/dt
        d=np.linalg.norm(z,axis=0)
        rec=dict(peak_ax=max(abs(ax)),peak_ay=max(abs(ay)),peak_offset_per_h=max(d),p95_offset_per_h=np.percentile(d,95),rms_rate_per_h=np.sqrt(np.mean(speed**2)))
        rows.append(dict(run_id=r['run_id'],variant=r['variant'],evidence='Proposed',level='Offline',**rec))
        by[r['variant']].append(rec)
    totals=[]
    for k,a in sorted(by.items()):
        avg={f:np.mean([t[f] for t in a]) for f in a[0]}
        print(k,len(a),np.round(list(avg.values()),5))
        totals.append(dict(variant=k,n=len(a),evidence='Proposed',level='Offline',**avg))
    for suffix,rr in [('runs',rows),('means',totals)]:write_rows('reports/'+stage+'/zmp_'+suffix+'.csv',rr)
if __name__=='__main__':screen(sys.argv[1])
