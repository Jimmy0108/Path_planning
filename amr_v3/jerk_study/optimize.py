"""P9. All feasibility tests precede performance ranking. SI units and explicitly labelled ms."""
from __future__ import annotations
from pathlib import Path
import json,sys,time,os,random,math
from collections import Counter
import numpy as np
from designs import (OPT,BUD,OBJ,decode,lhs,morris_design,morris_result,sobol_design,jansen_result,
                     fronts,environmental,offspring,parzen,rank_key)
from plugins import CFG,A,V,C,GROUPS
from storage import dump,ROOT,digest,normalize,utc,platform_state
from model_runner import Lab,World,write_rows
from designs import extension
SEED=CFG['simulator']['seed_optimizer']
STAGES=('LHS','Morris','Sobol','NSGA2','ScalarEA','Parzen','Validation')
SEARCH=STAGES[3:6]
def score(values):
    """Dimensionless weighted representative score, same engineering bounds for all groups."""
    return sum(w*values[k]/OPT['engineering_scales'][k] for k,w in OPT['weights'].items())
def mission(r):
    """Task-level objective vector and violation diagnostics in SI, resource in ms."""
    if not r['feasible']:
        amount=1.
        if r.get('ticks'):
            amount+=max(0.,1-r['clearance_lower_m']/A['d_safe_m'])
            amount+=float(r['collision_count']>0)+r['monitor_count']+r['miss_fraction']
            amount+=min(1.,r['terminal_error_m']/max(r.get('length_m') or 1.,1.))
        return None,amount
    values={k:r[k] for k in OPT['weights'] if k!='resource_ms'}
    values['resource_ms']=r['planning_ms']+r['smooth_ms']+r['callback_mean_ms']*r['ticks']
    assert all(math.isfinite(v) and v>=0 for v in values.values())
    return values,0.
def aggregate(rows):
    """Mean objectives only if all routes pass; utility retains failed observations as zero."""
    tasks=[mission(r) for r in rows];ok=[v for v,_ in tasks if v is not None]
    feasible=len(ok)==len(tasks);keys=OPT['weights']
    values={k:float(np.mean([v[k] for v in ok])) if feasible else None for k in keys}
    utility=float(np.mean([1./(1.+score(v)) if v else 0. for v,a in tasks]))
    return dict(**values,feasible=feasible,score=score(values) if feasible else None,
            utility=utility,valid_count=len(ok),total_count=len(rows),violation=float(sum(a for v,a in tasks)),
            success_count=sum(r['success'] for r in rows),valid_fraction=len(ok)/len(rows),
            reasons=dict(Counter(r['infeasibility'] for r in rows if not r['feasible'])),
            conditional_score=float(np.mean([score(v) for v in ok])) if ok else None)
def flat(r):
    """Flatten parameters in candidate records for CSV; null denotes absent or infeasible values."""
    return {**{k:v for k,v in r.items() if k not in ('X','adjust','ids','reasons')},
        **{'x_'+str(i):v for i,v in enumerate(r['X'])},
        **{'param_'+k:v for k,v in r['adjust'].items()},'reasons':json.dumps(r['reasons']),'ids':' '.join(r['ids'])}
def read_candidates(stage,group):
    """Read immutable candidate histories."""
    return [json.loads(t) for t in (ROOT/('P9_'+stage)/(group+'.jsonl')).read_text().splitlines()]
def nominate(history):
    """Select the minimum common score on the feasible Pareto front, if one exists."""
    fronts(history)
    candidates=[r for r in history if r['rank']==0 and r['feasible']]
    return min(candidates,key=rank_key) if candidates else None
class Evaluation:
    """Group-stage evaluator. Ledger checkpoint after every scenario and every candidate."""
    def __init__(self,lab,group,method):
        self.lab=lab;self.group=group;self.method=method;self.file=ROOT/lab.stage
        self.start=time.monotonic()
        self.budget=BUD['sobol_wall_cap_per_group_s'] if method=='Sobol' else BUD['wall_cap_per_group_per_search_s']
        self.history=[];self.params=OPT['factors'][group]
        split='validation' if method=='Validation' else 'train'
        self.routes=[World(*spec) for spec in OPT[split]]
        self.seeds=OPT[split+'_seeds'];self.base=extension['architecture'].get(group,group)
        self.planner=GROUPS[self.base][0]
        assert len(self.seeds)==len(self.routes)
        self.reason='evaluation_budget'
    def evaluate(self,X,iteration=0,meta=None):
        """One row per parameter vector, all routes, identical paired scenario streams."""
        # Prepare only the current small batch. Candidate cost includes controller execution,
        # planning and smoothing; planning measurement is counted once per unique config.
        group=self.group;out=[]
        X=np.atleast_2d(X)
        for off in range(0,len(X),16):
            if time.monotonic()-self.start>=self.budget:
                self.reason='wall_cap';break
            part=X[off:off+16]
            self.lab.p.prepare([(w,self.planner,decode(group,x)) for x in part for w in self.routes])
            for j,x in enumerate(part,off):
                if time.monotonic()-self.start>=self.budget:
                    self.reason='wall_cap';break
                i=len(self.history)+1;start=time.monotonic();t=utc()
                adj=decode(group,x);meta_i={} if meta is None else meta[j]
                cid=f'{group}_{i:04d}'
                r=[]
                for w,seed in zip(self.routes,self.seeds):
                    row=self.lab.case(f'{cid}_{w.id}_{w.idx}',self.method,w,self.base,seed=seed,
                         mode=OPT['mode'],s=OPT['smoother'],model=OPT['model'],effects=OPT['effects'],
                         adj=adj,extra=dict(variant=group,candidate=cid,generation=iteration,optimizer=self.method,
                         eval_count=i,design_hash=digest(OPT),**meta_i))
                    r.append(row)
                cand=dict(candidate=cid,evidence='Proposed',level='Kinematic Simulation',group=group,method=self.method,
                      eval_count=i,generation=iteration,seed_optimizer=SEED,adjust=adj,X=x.tolist(),param_hash=digest(adj),
                      started_utc=t,eval_wall_s=time.monotonic()-start,elapsed_wall_s=time.monotonic()-self.start,
                      ids=[q['run_id'] for q in r],**aggregate(r),**meta_i)
                with (self.file/(group+'.jsonl')).open('a') as f:f.write(json.dumps(normalize(cand),allow_nan=False)+'\n')
                self.history.append(cand);out.append(cand)
        return out
    def run(self):
        """Run a complete phase, retaining independent saltation and optimization designs."""
        m=self.method;g=self.group;seed=SEED+100*int(g[1:].rstrip("J"));d=len(self.params)
        result={};budget=0
        if m=='LHS':
            budget=BUD['pilot_candidates'];self.evaluate(lhs(budget,d,seed+1))
        elif m=='Morris':
            X,meta=morris_design(BUD['morris_trajectories'],d,BUD['morris_levels'],seed+2)
            budget=len(X)
            rows=self.evaluate(X,meta=[dict(trajectory=i,changed_dimension=j) for i,j in meta])
            if len(rows)==budget:
                for response in ['utility','valid_fraction']:
                    result[response]=morris_result(X,[r[response] for r in rows],meta,self.params,seed+12)
        elif m=='Sobol':
            effects=json.loads((ROOT/'P9_Morris'/f'{g}_result.json').read_text())
            top=[r['factor'] for r in effects['utility'][:BUD['sobol_factors']]]
            n=BUD['sobol_base'];ix=[self.params.index(t) for t in top]
            X=sobol_design(n,d,ix,seed+3);budget=len(X)
            codes=['A','B']+['AB_'+k for k in top]
            rows=self.evaluate(X,meta=[dict(block=codes[i//n],base_row=i%n) for i in range(budget)])
            if len(rows)==budget:
                for response in ['utility','valid_fraction']:
                    result[response]=jansen_result([r[response] for r in rows],n,top,seed+13)
            result['active']=top
        elif m in SEARCH:
            n=BUD['population'];budget=n*BUD['generations'];scalar=m=='ScalarEA'
            rng=np.random.default_rng(seed+5)
            pop=self.evaluate(lhs(n,d,seed+4),iteration=1)
            if m=='Parzen':
                for i in range(n,budget):
                    if self.reason=='wall_cap':break
                    self.evaluate(parzen(self.history,rng),iteration=i//n+1)
            elif len(pop)==n:
                pop=environmental(pop,n,scalar)
                for iteration in range(2,BUD['generations']+1):
                    children=self.evaluate(offspring(pop,n,rng),iteration=iteration)
                    pop=environmental(pop+children,n,scalar)
                    if self.reason=='wall_cap':break
            winner=nominate(self.history)
            result['nomination']=winner['candidate'] if winner else None
            frontier=[r for r in self.history if r['feasible'] and r['rank']==0]
            dump(self.file/f'{g}_pareto.json',frontier)
        elif m=='Validation':
            chosen=[]
            for source in SEARCH:
                r=nominate(read_candidates(source,g))
                if r is not None:chosen.append(r)
            budget=len(chosen)
            vals=self.evaluate([r['X'] for r in chosen],meta=[
                dict(source_method=r['method'],source_candidate=r['candidate'],train_score=r['score']) for r in chosen]) if chosen else []
            if vals:
                winner=min(vals,key=lambda r:(not r['feasible'],r['total_count']-r['valid_count'],
                             r['conditional_score'] if r['conditional_score'] is not None else math.inf,
                             r['train_score'],r['source_method']))
                result['selection']=winner
            else:result['selection']=None
        else:raise ValueError(m)
        result.update(group=g,method=m,wall_s=time.monotonic()-self.start,wall_limit_s=self.budget,
            design=OPT['factors'][g],eval_count=len(self.history),eval_budget=budget,stop=self.reason,
            feasible_count=sum(r['feasible'] for r in self.history),mission_count=sum(r['total_count'] for r in self.history))
        dump(self.file/f'{g}_result.json',result)
        print('END',m,g,'spent_s',round(result['wall_s'],2),'feasible',result['feasible_count'],'/',len(self.history),self.reason,flush=True)
        return result
def phase(name):
    """Apply identical stage design to the extension groups under equal wall clocks."""
    if name not in STAGES:raise ValueError(name)
    if name=='LHS':
        assert (ROOT/'MotionPilot'/'selection.json').exists() and Path('reports/unit_checks.log').exists()
        dump(ROOT/'search_design_before_lhs.json',dict(utc=utc(),design=OPT,sha256=digest(OPT)))
    else:
        assert (ROOT/('P9_'+STAGES[STAGES.index(name)-1])/'completed.json').exists()
        assert digest(OPT)==json.loads((ROOT/'search_design_before_lhs.json').read_text())['sha256']
    lab=Lab('P9_'+name);folder=ROOT/lab.stage
    order=list(extension['architecture']);random.Random(SEED+STAGES.index(name)).shuffle(order)
    dump(folder/'order.json',order);total=[];summary=[]
    try:
        for group in order:
            job=Evaluation(lab,group,name)
            print('BEGIN',name,group,utc(),flush=True)
            report=job.run()
            total.extend(flat(r) for r in job.history);summary.append(report)
            assert len(job.history)==report['eval_budget'],f'{name} budget hit before experiment completion'
            # Do not retain a group's path buffers for the other groups.
            lab.legs.clear();lab.p.cache.clear()
            # Cached MAT files remain in their original folder. Subsequent groups
            # have distinct plan directories even for identical parameter vectors.
            lab.p.root=folder/'_plans'/('after_'+group)
            lab.p.root.mkdir()
        write_rows(folder/'candidates.csv',total)
        if name in ('Morris','Sobol'):
            write_rows(folder/'sensitivity.csv',[dict(group=d['group'],response=key,**entry)
                        for d in summary for key in ['utility','valid_fraction'] for entry in d[key]])
    finally:lab.close()
    dump(folder/'completed.json',dict(timestamp=utc(),groups=summary,eval_count=len(total),missions=len(lab.rows)))
    print('COMPLETE',name,len(total),len(lab.rows),flush=True)
if __name__=='__main__':
    for stage in sys.argv[1:]:phase(stage)
