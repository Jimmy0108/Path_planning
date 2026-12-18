"""Prespecified diagnostics. No change to primary runs, budgets or holdout selection."""
from pathlib import Path
import json,random,sys,subprocess
import numpy as np
from scipy.ndimage import distance_transform_edt
from baseline import ROUTES,write_rows,record_plan,prior
from planning import World,Planners
from storage import ROOT,snapshot,dump
from runner import Lab,Leg
from control import M
from designs import OPT,lhs

def field(sk,h):
    """Exact distances in m to all 8-neighbour graph segments for lattice queries."""
    y,x=sk.shape
    z=np.zeros((2*y-1,2*x-1),bool)
    z[::2,::2]=sk
    z[1::2,1::2]=(sk[1:,1:]&sk[:-1,:-1])|(sk[1:,:-1]&sk[:-1,1:])
    return distance_transform_edt(~z)[::2,::2]*(h/2)

class EdgeBatch:
    """Use MATLAB segmentField instead of pixel EDT, keeping the same graph and A*."""
    def __init__(self,target):
        self.file=target/'requests.json'
    def run(self,jobs):
        """Submit a single batch of MATLAB planner inputs in m and rad."""
        if not jobs:return
        dump(self.file,jobs)
        subprocess.run(['matlab','-singleCompThread','-batch',
            f"addpath('matlab'); planEdgeBatch('{self.file}')"],check=True)
    def close(self):
        """Subprocess has already exited."""

def exact():
    """Reconstruct Eq.24 on the graph links for 15 route pairs, weight 0:0.1:2."""
    stage='Eq24_segments';sha=snapshot(stage);folder=ROOT/stage
    lab=Planners(folder/'_plans');lab.mat=EdgeBatch(lab.root)
    work=[(World(m,i),'PaperGrid',{'wv':k/10}) for m,i in ROUTES for k in range(21)]
    result=[];fields={}
    try:
        lab.prepare(work)
        for w,planner,adj in work:
            p=lab.plan(w,planner,adj);weight=adj['wv'];idx=round(10*weight)
            if w.id not in fields:
                fields[w.id]=field(w.a['skeleton'].astype(bool),float(w.a['h']))
            d=fields[w.id]
            sk=w.a['skeleton'].astype(bool)
            assert np.max(d[sk])==0
            ref=f'{w.id}_{w.idx}_w{idx:02d}'
            px=json.loads((ROOT/'Eq24'/ref/'metrics.json').read_text())
            if idx==0:assert p.info['raw_hash']==px['raw_hash']
            p.settings.update(voronoi_distance='euclidean_to_8_neighbor_graph_segments',pixel_control='Eq24/'+ref)
            p.info.update(w_v=weight,max_node_term_on_skeleton_m=0.,pixel_raw_identical=p.info['raw_hash']==px['raw_hash'],
                field_max_difference_m=float(abs(w.a['dV']-d).max()))
            if p.info['plan_success']:
                ix,iy=np.floor(p.path[:,:2]/float(w.a['h'])).astype(int).T
                p.info['mean_dv_m']=np.mean(d[iy,ix])
            result.append(record_plan(stage,sha,w,'G7',f'w{idx:02d}',p))
    finally:lab.close()
    assert len(result)==315
    write_rows(folder/'summary.csv',result)
    print('Eq24 segments',len(result),'same path as pixel',sum(x['pixel_raw_identical'] for x in result),
          'at w=0.8',sum(x['pixel_raw_identical'] for x in result if x['w_v']==.8),flush=True)

class SegmentLab(Lab):
    """Same G7 solver and longitudinal command on independently archived references."""
    def leg(self,w,g,s,adj,source):
        """Load validated Eq.24 segment paths, no holdout data. Poses in m and rad."""
        assert g=='G7' and source=='Eq24_segments'
        k=(w.id,w.idx)
        if k not in self.legs:self.legs[k]=Leg(w,prior(source,f'{w.id}_{w.idx}_w08'),s)
        return self.legs[k]

def segment_control():
    """Three executable P6 models on the edge-projection reference."""
    lab=SegmentLab('P6_segments')
    try:
        for m,i in ROUTES:
            for model in ('literal_omegaN0','corrected','corrected_delta'):
                lab.case(f'{m}_{i}_{model}','segment_projection',World(m,i),'G7',model=model,source='Eq24_segments',
                         extra={'variant':model,'distance_convention':'graph_segments'})
    finally:lab.close()
    assert len(lab.rows)==45

def pid():
    """Feedforward + P, PI, PID using matched synthetic first-order lag. Gains in SI."""
    lab=Lab('P6_PID');design={}
    for name in ('P','PI','PID'):
        design[name]=dict(Kp=M['Kp'],Ki=M['Ki'] if 'I' in name else 0.,Kd=M['Kd'] if 'D' in name else 0.)
    dump(ROOT/lab.stage/'design.json',design)
    try:
        for m,i in ROUTES:
            for variant,adj in design.items():
                lab.case(f'{m}_{i}_{variant}','longitudinal_ablation',World(m,i),'G7',source='P2',adj=adj,
                   effects=('lag',),extra={'variant':variant})
    finally:lab.close()
    assert len(lab.rows)==45

def masks():
    """Same RPP, raw reference policy, three training routes, 30 paired disturbances per mask."""
    lab=Lab('P3_LHS')
    X=lhs(30,2,41167)
    work=[]
    for j,(a,b) in enumerate(X):
        for mid,i in OPT['train']:
            w=World(mid,i)
            order=list(range(4));random.Random(67861+j).shuffle(order)
            for k in order:
                # The same random scene and full weights underlie each quadruple.
                # A disabled term always receives zero.
                d=float(a*OPT['bounds']['lambda_D'][1]);s=float(b*OPT['bounds']['lambda_S'][1])
                seed=1001+j
                work.append(dict(name=mid,i=i,rid=f'{mid}_{i}_{seed}_V{k}',exp='paired_field_masks',g='G8',seed=seed,
                    mode='native',s='S0',effects=OPT['holdout_effects'],
                    adj={'lambda_D':d if k&1 else 0.,'lambda_S':s if k&2 else 0.},
                    extra={'variant':f'V{k}','lhs_D':d,'lhs_S':s,'design_seed':41167}))
    dump(ROOT/lab.stage/'design.json',work)
    try:
        lab.p.prepare([(World(j['name'],j['i']),'Hybrid',j['adj']) for j in work])
        for job in work:
            w=World(job.pop('name'),job.pop('i'))
            lab.case(w=w,**job)
    finally:lab.close()
    assert len(lab.rows)==360
if __name__=='__main__':
    for arg in sys.argv[1:]:
        {'Eq24_segments':exact,'P6_segments':segment_control,'P6_PID':pid,'P3_LHS':masks}[arg]()
        print(arg,'complete',flush=True)
