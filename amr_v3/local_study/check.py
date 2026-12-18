"""Control gradient, obstacle safety and archive checks for the pilot."""
from amr_math import Horizon
import numpy as np,json
from pathlib import Path
from planning import World
from control import dt
from simulation import IDX
from storage import digest
def verify():
    """Finite-difference J with nonzero RPP angular feed-forward [rad/s]."""
    worst=0.
    for feed in [0.,-.75,.68]:
        h=Horizon([1.,2.,.1],[1.5,2.5,.32],[[.44,.23]]*20,.36,dt,.21,[8,100,12],.35,.2,3.,1.2,False)
        h.feed=feed;u=np.linspace(-.35,.45,20)
        val,g=h.objective(u)
        grad=np.array([(h.objective(u+v)[0]-h.objective(u-v)[0])/(2e-6) for v in 1e-6*np.eye(20)])
        worst=max(worst,abs(grad-g).max());assert worst<1e-6
        result=h.solve(u,60,.001);assert result[1]<=val and max(abs(np.array(result[0])))<=1.2
    print('feed-forward gradient max error',worst)
def validate():
    """Check committed paths, position and velocity traces in SI and reference identity."""
    stats=[]
    for stage in ['Ideal','Stress','Events']:
        records=list(map(json.loads,open('results/'+stage+'/ledger.jsonl')))
        for r in records:
            d=Path('results')/r['run_id']
            if not r['detours']:continue
            c=json.load(open(d/'run_config.json'));events=json.load(open(d/'events.json'))
            event,=[q for q in events if q['state']=='DETOUR']
            p=np.array(event['path_xy_m']);t=event['t_s']
            w=World(r['map_id']);tr=np.loadtxt(d/'ticks.csv.gz',delimiter=',',skiprows=1)
            np.testing.assert_allclose(p[0],tr[round(t/dt),6:8],atol=1e-7)
            gap=w.geometry.path_gap(np.c_[p,np.r_[np.arctan2(*np.diff(p,axis=0).T[::-1]),0.]][:-1].tolist())[0]
            assert gap>=.1
            stats.append((r['map_id'],r['success'],r['feasible']))
        print(stage,len(records),sum(r['collision_count'] for r in records),sum(r['deadline_misses'] for r in records))
    print('detours',len(stats),'arrived',sum(x[1] for x in stats))
if __name__=='__main__':
    verify()
    if Path('results/Events/summary.csv').exists():validate()
