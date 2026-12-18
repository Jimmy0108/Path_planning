"""Proposed stop and restart probes. Metres, radians, seconds."""
from campaign import *
import model_runner as driver
from events import Truth
from baseline import write_rows
class Pedestrian(Truth):
    def __init__(self,w,seed,scenario):
        """One crossing disc, stops at centre at t=5 s."""
        super().__init__(w,seed,scenario)
        self.resume={'stay':None,'early':8.,'late':10.}[scenario]
        x=6.+np.random.default_rng(seed+10000).uniform(-.12,.12)
        self.tracks=[[x,2.025,.27,0.,.6]]
    def actors(self,t):
        """Piecewise motion, changes on the 50 ms simulation clock."""
        x,y,r,v,u=self.tracks[0]
        elapsed=min(t,5.)+max(0.,t-(self.resume or 999.))
        y+=elapsed*u
        if y>=self.w.height-.2-r:return []
        return [(x,y,r,0.,u if t<5 or self.resume and t>=self.resume else 0.)]
    def description(self):
        """Serializable stopping schedule in s."""
        return dict(super().description(),stop_s=5.,resume_s=self.resume)
def run():
    """Test frozen controllers on identical obstacle and sensor streams."""
    driver.Truth=Pedestrian
    f=json.load(open('../results/freeze.json'))
    lab=Lab('Pedestrian')
    choices={k:f['selected'][k] for k in ('G11J','G12')}
    choices['G13']=['G13',choices['G11J'][1]]
    dump(ROOT/lab.stage/'design.json',dict(models=choices,seeds=[9101,9130],scenarios=['stay','early','late'],effects=full))
    try:
        for sc in ('stay','early','late'):
            for seed in range(9101,9131):
                order=list(choices);random.Random(seed).shuffle(order)
                for name in order:
                    group,cfg=choices[name]
                    lab.case(f'{sc}_{seed}_{name}',sc,World('M6'),group,seed=seed,effects=full,scenario=sc,adj=cfg,extra=dict(variant=name))
    finally:lab.close()
    assert len(lab.rows)==270
    totals=[]
    for sc in ('stay','early','late'):
        for name in choices:
            a=[r for r in lab.rows if r['variant']==name and r['experiment']==sc]
            ok=[r for r in a if r['feasible']]
            totals.append(dict(scenario=sc,variant=name,n=len(a),valid=len(ok),detours=sum(t.get('detours',0) for t in a),valid_detours=sum(t.get('detours',0) for t in ok),collisions=sum(t.get('collision_count',0) for t in a),stops=sum(t.get('monitor_count',0) for t in a),reasons=str(Counter(t['infeasibility'] for t in a if not t['feasible'])),evidence='Proposed',level='Kinematic Simulation',**{k:np.mean([t[k] for t in ok]) if ok else None for k in ['navigation_time_s','yield_s','dynamic_lower_m','jerk_rms_mps3','distance_m']}))
    write_rows('reports/pedestrian.csv',totals)
if __name__=='__main__':run()
