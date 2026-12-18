"""Config-driven experiments. Unit convention m,s,rad and explicitly labelled ms."""
from __future__ import annotations
from pathlib import Path
import itertools,os,sys,json,time,shutil,gzip,csv,random
from collections import defaultdict
from functools import lru_cache
import numpy as np
from plugins import A,V,C,W,P,CFG,GROUPS,NAMES,params
from storage import ROOT,begin,finish,plot_route,save_path,dump,snapshot,digest,normalize,platform_state
from planning import World,Planners,Plan,LOCAL,key
from control import CTRL
from model_sim import Leg,Truth,loop,COLS,IDX,STATES,SOLVER
from baseline import prior,ROUTES,BASE,VARIANTS,write_rows
def cool():
    """Bound resource use between observations. Never alter a host or motor setting."""
    state=platform_state()
    if (state['cpu_package_degC'] or 0)>=90:
        until=time.monotonic()+12.
        while time.monotonic()<until:
            time.sleep(.35)
            if (platform_state()['cpu_package_degC'] or 0)<79:break
    if shutil.disk_usage('.').free<3*2**30:raise OSError('Disk reserve reached')
def same_plan(w,group,stage='P2',variant=''):
    """Load P2 or P3 raw data by ID, without a new planning measurement."""
    if group in ('G10','G11','G12','G13'):group='G8'
    g={'G3':'G2','G4':'G2','G9':'G8'}.get(group,group)
    return prior(stage,f'{w.id}_{w.idx}_{variant or g}')
def csv_trace(path,tr):
    """Compressed, high-precision CSV including skipped and failed trials."""
    with gzip.open(path,'xt',encoding='ascii',compresslevel=2,newline='') as f:
        np.savetxt(f,tr,delimiter=',',fmt='%.10g',comments='',header=','.join(COLS))
class Lab:
    """Batch-scoped plan cache and immutable raw outputs."""
    def __init__(self,stage):
        self.stage=stage;self.sha=snapshot(stage);self.p=Planners(ROOT/stage/'_plans')
        self.rows=[];self.legs={};self.warmed=set()
        dump(ROOT/stage/'trace_codes.json',dict(stage=STATES,solver_code=SOLVER,columns=COLS,
              units='SI, rad, timing ms. Row t contains pose BEFORE applying the command. x_next is at t+dt.',
              ddl='callback is observed state through applied command including simulation safety logic, without DDS',
              utc='UTC timestamp on run config, relative simulation ticks',configuration=CTRL))
    def close(self):
        """End workers, retain per-case data and summary even on interruption."""
        self.p.close()
        if self.rows:write_rows(ROOT/self.stage/'summary.csv',self.rows)
    def leg(self,w,g,s,adj,source):
        """Validated reference shared across controller variants. SI and rad."""
        m=GROUPS[g][0]
        ident=(key(w,m,adj),s,source)
        if ident not in self.legs:
            if source=='P2':plan=same_plan(w,g)
            elif source in VARIANTS:plan=same_plan(w,g,'P3',source)
            else:plan=self.p.plan(w,m,adj)
            self.legs[ident]=Leg(w,plan,s)
        return self.legs[ident]
    def case(self,rid,exp,w,g,seed=401,s='S1',mode='shared',model='corrected_delta',
             effects=(),scenario='base',adj=None,source='fresh',extra=None):
        """Run one kinematic case. Inputs m/rad via World. Keep every outcome."""
        cool()
        adj=adj or {};extra=extra or {}
        if g not in ('G7','G10','G11','G12','G13'):model=''
        planner,controller=GROUPS[g]
        adj=dict(adj,architecture=g)
        worlds=[World('Door',i) for i in (2,3)] if w.id=='Door' else [w]
        legs=[self.leg(w1,g,s,adj,source) for w1 in worlds]
        truth=Truth(w,seed,scenario)
        par={};h=None;declared={};tsetup=0.
        failure=next((l.plan.info['plan_failure'] or l.info.get('reference_status','invalid') for l in legs if not l.success),'')
        if model=='strict_literal':failure='Eq34_omega_N_undefined'
        if (controller!='PID_MPC' or g in ('G11','G13')) and not failure:
            controller='RPP' if g in ('G11','G13') else controller
            h=self.p.controller();par=params(controller,adj);t=time.perf_counter()
            declared=h.setup(NAMES[controller],True,par,*w.crop(w.start),30000+seed)
            tsetup=1000*(time.perf_counter()-t)
            unused=set(par)-set(declared)
            if unused:raise RuntimeError(f'Unexpected undeclared parameters {unused}')
            declared={k:v for k,v in declared.items() if not k.startswith('amr_lab_')}
        if g in ('G11','G13'):controller='RPP_PID_MPC'
        settings=dict(plan=[l.plan.settings for l in legs],controller=NAMES.get(controller,controller),
                      local_radius_m=LOCAL,overrides=par,plugin_actual=declared,control=CTRL,mode=mode,model=model,
                      algorithm_override=adj,scenario=scenario,truth=truth.description(),effects=sorted(effects),
                      terminal_policy='precision' if adj.get('fine_dock') else mode,
                      estimator='command_replay' if adj.get('observer') else 'delayed_sensors',
                      smoother=s,reference_key=[l.key for l in legs],source=source,extra=extra)
        folder,row=begin(self.stage,rid,self.sha,w,exp,g,settings,level='Kinematic Simulation' if not failure else 'Offline',
             seed=seed,evidence='Reproduced' if g=='G7' and model in ('strict_literal','literal_omegaN0') else 'Proposed')
        row.update(controller=controller,mode=mode,terminal_policy=settings['terminal_policy'],model=model,effects='+'.join(sorted(effects)) or 'ideal',
                   scenario=scenario,controller_setup_ms=tsetup,reference_hash=digest([l.key for l in legs]),**extra)
        row.update(legs[0].plan.info)
        row.update(legs[0].info)
        row.update(plan_success=all(l.success for l in legs),
                   planning_ms=sum(l.plan.info['planning_ms'] for l in legs),
                   smooth_ms=sum(l.info['smooth_ms'] for l in legs),
                   length_m=sum(l.info['length_m'] for l in legs) if not failure else None,
                   fallback=any(l.info['fallback'] for l in legs))
        if len(legs)>1:
            row.update(raw_length_m=sum(l.plan.info['raw_length_m'] for l in legs) if not failure else None,
                       reference_length_m=sum(l.info['reference_length_m'] for l in legs) if not failure else None)
        raw=np.vstack([l.plan.raw for l in legs])
        final=np.vstack([l.smoothed for l in legs])
        reference=np.vstack([l.path for l in legs])
        events=[]
        if failure:
            tr=np.empty((0,len(COLS)));row.update(success=False,feasible=False,failure_reason=failure,
                              infeasibility=failure,ticks=0,elapsed_s=None,navigation_time_s=None,controller_error='')
        else:
            tr,met,events=loop(w,legs,truth,h,controller,mode,model,adj,seed,set(effects))
            row.update(met)
        if h:h.clear()
        save_path(folder/'path_raw.csv',raw);save_path(folder/'path_final.csv',final)
        save_path(folder/'reference.csv',reference)
        dump(folder/'validation.json',[dict(planning=l.plan.info,smoothing=l.info,candidates=l.details,
            start=l.w.start,goal=l.w.goal,hash=l.key) for l in legs])
        dump(folder/'events.json',events)
        csv_trace(folder/'ticks.csv.gz',tr)
        plot_route(folder/'route.svg',w,[raw,reference],tr[:,1:3])
        row['host_end_temp_C']=platform_state()['cpu_package_degC']
        row=finish(folder,row)
        with (ROOT/self.stage/'ledger.jsonl').open('a') as f:f.write(json.dumps(row,ensure_ascii=False,allow_nan=False)+'\n')
        self.rows.append(row)
        if len(self.rows)%10==0 or len(self.rows)<4:
            print(self.stage,len(self.rows),rid,'OK',sum(q['success'] for q in self.rows),
                  'last',row['failure_reason'],'T',row['host_end_temp_C'],flush=True)
        return row
def schedule(stage):
    """Yield comparisons prescribed by sheet 12; v3 G groups only."""
    if stage in ('P3_control','P4_control','P5','P6'):
        for name,i in ROUTES:
            w=World(name,i);base=f'{name}_{i}'
            if stage=='P3_control':
                for v in VARIANTS:
                    yield dict(rid=f'{base}_{v}',exp='V_ablation',w=w,g='G8',source=v,s='S0',mode='native',extra={'variant':v})
            elif stage=='P4_control':
                for g,s in itertools.product(BASE[:4],['S0','S1','S2','S3']):
                    yield dict(rid=f'{base}_{g}_{s}',exp='smoother_ablation',w=w,g=g,source='P2',s=s,mode='native')
            elif stage=='P5':
                for mode in ('native','fixed','shared'):
                    groups=list(GROUPS)
                    random.Random(1100+100*i+ord(name[-1])).shuffle(groups)
                    for g in groups:
                        if g=='G7':continue
                        yield dict(rid=f'{base}_{g}_{mode}',exp='local_global',w=w,g=g,mode=mode,source='P2')
            elif stage=='P6':
                for model in ('strict_literal','literal_omegaN0','corrected','corrected_delta'):
                    yield dict(rid=f'{base}_{model}',exp='G7_equations',w=w,g='G7',model=model,source='P2',mode='shared')
                yield dict(rid=f'{base}_native',exp='G7_native',w=w,g='G7',source='P2',mode='native')
    else: raise ValueError(stage)
def main(stage):
    """No overwritten stage outputs. See stage/ledger.jsonl for completed cases."""
    lab=Lab(stage)
    try:
        for spec in schedule(stage):lab.case(**spec)
    finally:lab.close()
    print('Complete',stage,len(lab.rows),sum(q['success'] for q in lab.rows),flush=True)
if __name__=='__main__':
    for arg in sys.argv[1:]:main(arg)
