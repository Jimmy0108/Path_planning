"""MATLAB and native Humble global planning. Grid cells are 0-based here, SI otherwise."""
from pathlib import Path
from dataclasses import dataclass
from functools import lru_cache
import json,os,time,subprocess,shutil
import numpy as np
from scipy.io import loadmat
from plugins import CFG,P,C,A,W,NAMES,params
from storage import dump,digest,save_path,utc
import amr_nav,amr_math

RADIUS=np.hypot(A['length_m'],A['width_m'])/2
GLOBAL=RADIUS+A['d_safe_m']+W['global_safety_pad_m']
LOCAL=RADIUS  # planner margin is separately enforced by the swept monitor
H=W['resolution_m']
def cost_bytes(distance,radius,decay,extent,global_map):
    """Cell clearance lower bounds m -> occupancy bytes. 254 lethal, 253 inscribed."""
    soft=np.floor(252*np.exp(-decay*np.maximum(distance-radius,0))).astype('uint8')
    soft[distance>radius+extent]=0
    soft[distance<radius]=254 if global_map else 253
    soft[distance<=0]=254
    return np.ascontiguousarray(soft)
@lru_cache(None)
def data(name):
    """Load immutable MATLAB fixture in m, origin bottom-left."""
    if name.startswith('H') and not Path('results/freeze.json').exists():raise RuntimeError('Holdout is sealed')
    a=loadmat('inputs/'+name+'.mat')
    assert abs(float(a['h'])-H)<1e-12 and np.array_equal(a['blocked'],a['dcell']<GLOBAL)
    a['global']=cost_bytes(a['dcell'],GLOBAL,W['global_cost_decay'],W['global_soft_extent_m'],True)
    a['local']=cost_bytes(a['dcell'],LOCAL,W['local_cost_decay'],W['local_soft_extent_m'],False)
    a['geometry']=amr_math.Geometry(A['length_m'],A['width_m'],W['sweep_step_m'],a['R'].tolist())
    a['hash']=digest(a['occ'].tobytes()+a['R'].tobytes()+np.array([H],float).tobytes())
    return a
class World:
    """World by ID and one-based pair index. Poses m,m,rad."""
    def __init__(self,name,idx=1):
        self.id=name;self.idx=idx;a=data(name);self.a=a
        self.rects=a['R'];self.map_hash=a['hash'];self.G=a['global'];self.L=a['local']
        self.width=float(a['W']);self.height=float(a['H'])
        self.start=a['pairs'][idx-1,:3].tolist();self.goal=a['pairs'][idx-1,3:].tolist()
        self.geometry=a['geometry']
        assert all(self.geometry.gap(p)>=A['d_safe_m'] for p in (self.start,self.goal))
    def crop(self,pose):
        """Aligned square local window in map coordinates. Return bytes, x0 and y0 m."""
        n=W['local_cells'];r,c=self.L.shape
        x=max(0,min(c-n,int(pose[0]/H)-n//2));y=max(0,min(r-n,int(pose[1]/H)-n//2))
        return np.ascontiguousarray(self.L[y:y+n,x:x+n]),x*H,y*H

def arguments(method,adjust):
    """Planner-only parameters. Other controller tuning never alters a raw path."""
    if method=='Grid':return [float(adjust.get('heuristic_weight',1.)),0.]
    if method=='PaperGrid':return [1.,float(adjust.get('wv',P['wv']))]
    if method=='Hybrid':return [float(adjust.get('lambda_D',P['lambda_D'])),float(adjust.get('lambda_S',P['lambda_S']))]
    return params(method,adjust)
def key(world,method,adj):
    """Stable settings key, including route and map ID."""
    return f'{world.id}_{world.idx}_{method}_'+digest(arguments(method,adj))[:20]
class Matlab:
    """Start one MATLAB interpreter for a batch. Commands and results use local files."""
    def __init__(self,folder):
        self.root=folder; self.worker=None;self.jobs=0
    def wait(self,path,timeout):
        """Wait for an atomic response, timeout in s."""
        end=time.monotonic()+timeout
        while not path.exists():
            if self.worker.poll() is not None:raise RuntimeError(f'MATLAB terminated; see {self.root}/matlab.log')
            if time.monotonic()>end:raise TimeoutError(str(path))
            time.sleep(.025)
    def run(self,jobs):
        """Submit MATLAB planner jobs and wait for all saved MAT outputs."""
        if not jobs:return
        if self.worker is None or self.worker.poll() is not None:
            self.root.mkdir(parents=True,exist_ok=True)
            self.channel=self.root/f'ipc_{time.time_ns()}';self.channel.mkdir()
            self.log=(self.root/'matlab.log').open('a')
            self.worker=subprocess.Popen(['matlab','-singleCompThread','-batch',f"addpath('matlab'); planService('{self.channel}')"],
                 stdout=self.log,stderr=subprocess.STDOUT)
            self.wait(self.channel/'ready',150)
        self.jobs+=1
        req=self.channel/'request.tmp'
        dump(req,jobs);req.rename(self.channel/'request.json')
        res=self.channel/'response.txt';self.wait(res,120+10*len(jobs))
        msg=res.read_text().strip()
        res.rename(self.channel/f'{self.jobs}_response.txt')
        (self.channel/'last.json').rename(self.channel/f'{self.jobs}_request.json')
        if msg!='ok':raise RuntimeError(msg)
    def close(self):
        """Request a clean worker exit."""
        if self.worker is not None:
            (self.channel/'stop').touch()
            self.worker.wait(timeout=120);self.log.close();self.worker=None

@dataclass
class Plan:
    """API samples and normalized samples in m,m,rad. Solve time ms."""
    raw:np.ndarray
    path:np.ndarray
    info:dict
    settings:dict

def normalized(raw,w,method):
    """Retain exact native file separately. Adapter fixes sub-cell start/goal offsets only."""
    if len(raw)<2 or not np.isfinite(raw).all():return np.empty((0,3)),'empty_or_nonfinite'
    p=raw.copy()
    errors=np.linalg.norm(p[[0,-1],:2]-np.array([w.start[:2],w.goal[:2]]),axis=1)
    if np.max(errors)>np.sqrt(2)*H+1e-6:return p,'endpoint_mismatch'
    p[0,:2]=w.start[:2];p[-1,:2]=w.goal[:2]
    if method not in ('Hybrid','SmacHybrid'):
        p=p[np.r_[True,np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1)>1e-7]]
        d=np.diff(p[:,:2],axis=0)
        p[:-1,2]=np.arctan2(d[:,1],d[:,0])
    p[-1,2]=w.goal[2]
    return p,''
def length(p):
    """Polyline length m."""
    return float(np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1).sum())
def pose_chain(w,p):
    """Include initial and final rotations at the reference point, m and rad."""
    return np.vstack([w.start,p,w.goal])
def validate(w,p):
    """Return raw path safety with contact, lower/sampled clearance m and status."""
    if len(p)<2 or not np.isfinite(p).all():return (None,None,False,'no_path')
    if np.linalg.norm(p[0,:2]-w.start[:2])>1e-6 or np.linalg.norm(p[-1,:2]-w.goal[:2])>1e-6:
        return (None,None,False,'endpoint_mismatch')
    # Check occupied pixels and adjacent cells at diagonal transitions.
    # The continuous swept OBB bound below also covers boundary grazes.
    delta=np.diff(p[:,:2],axis=0)
    lens=np.linalg.norm(delta,axis=1)
    if np.max(lens)>.3:return None,None,False,'path_jump'
    n=np.maximum(1,np.ceil(lens/(H*.5)).astype(int))
    edge=np.repeat(np.arange(len(n)),n)
    f=(np.arange(len(edge))-np.repeat(n.cumsum()-n,n))/n[edge]
    xy=np.vstack([p[edge,:2]+delta[edge]*f[:,None],p[-1,:2]])
    ix,iy=np.floor(xy/H).astype(int).T; occ=w.a['occ']
    if min(ix.min(),iy.min())<0 or ix.max()>=occ.shape[1] or iy.max()>=occ.shape[0]:
        return None,None,False,'outside_map'
    if np.any(occ[iy,ix]):return 0.,0.,False,'occupied'
    if np.any(occ[iy[1:],ix[:-1]]) or np.any(occ[iy[:-1],ix[1:]]):return 0.,0.,False,'corner_cut' 
    poses=pose_chain(w,p)
    low,gap,arg=w.geometry.path_gap(poses)
    if gap<=1e-12:return low,gap,False,'footprint_collision'
    if low<A['d_safe_m']:return low,gap,False,'clearance'
    return low,gap,True,''

class Planners:
    """One local Nav2 plugin host and a MATLAB batch worker per isolated process."""
    def __init__(self,folder):
        self.root=Path(folder);self.root.mkdir(parents=True,exist_ok=True)
        self.mat=Matlab(self.root);self.host=None;self.ctrl=None;self.cache={}
        self.pending={};self.count=0
    def prepare(self,requests):
        """Create raw MATLAB plans in one batch per requested set, SI."""
        jobs=[]
        for w,m,a in requests:
            k=key(w,m,a)
            if m in NAMES or k in self.cache or k in self.pending:continue
            f=self.root/(k+'.mat')
            if f.exists():raise FileExistsError(f)
            self.pending[k]=f
            jobs.append(dict(map=w.id,idx=w.idx,method=m,weights=arguments(m,a),dest=str(f)))
        self.mat.run(jobs)
    def controller(self):
        """Return independent local map host with common radius m."""
        if self.ctrl is None:self.ctrl=amr_nav.Host(H,float(LOCAL),W['local_soft_extent_m'],W['local_cost_decay'])
        return self.ctrl
    def plan(self,w,m,a=None):
        """Plan native or MATLAB, validate, and cache by exact planner-only settings."""
        a=a or {};k=key(w,m,a)
        if k in self.cache:return self.cache[k]
        args=arguments(m,a);expanded=aux=None;status=1;declared={};reason='';setup=None
        if m in NAMES:
            if self.host is None:self.host=amr_nav.Host(H,float(GLOBAL),W['global_soft_extent_m'],W['global_cost_decay'])
            t=time.perf_counter()
            declared=self.host.setup(NAMES[m],False,args,w.G,0.,0.,0)
            setup=(time.perf_counter()-t)*1e3
            if set(args)-set(declared):raise ValueError('Unconsumed overrides '+str(set(args)-set(declared)))
            t=time.perf_counter()
            try:raw,ms=self.host.plan(w.start,w.goal)
            except RuntimeError as exc:
                ms=(time.perf_counter()-t)*1e3;raw=[];reason='plugin_no_path: '+str(exc)
            raw=np.asarray(raw,float).reshape(-1,3)
        else:
            self.prepare([(w,m,a)])
            out=loadmat(self.pending.pop(k))
            raw=out['path'];ms=float(out['ms']);expanded=int(out['expanded']);aux=int(out['heuristic_expanded'])
            status=int(out['status'])
            reason={1:'',0:'no_path',-1:'expansion_limit',-2:'planner_timeout'}[status]
        p,msg=normalized(raw,w,m)
        t=time.perf_counter()
        lower,sampled,valid,why=validate(w,p)
        validation_ms=(time.perf_counter()-t)*1e3
        failure=reason or msg or why
        if ms>1000*P['max_time_s']:failure=failure or 'planner_timeout'
        skel=m=='PaperGrid' or (m=='Hybrid' and args[1]>0)
        dx=np.linalg.norm(raw[[0,-1],:2]-np.array([w.start[:2],w.goal[:2]]),axis=1) if len(raw) else [None,None]
        info=dict(planner=m,plan_key=k,planning_ms=ms,planner_setup_ms=setup,validation_ms=validation_ms,
            edt_ms=float(w.a['edt_ms']),skeleton_ms=float(w.a['skeleton_ms']) if skel else 0.,
            raw_length_m=length(raw) if len(raw)>1 else None,adapted_length_m=length(p) if len(p)>1 else None,
            raw_clearance_lower_m=lower,raw_clearance_sampled_m=sampled,expanded=expanded,heuristic_expanded=aux,
            start_offset_m=dx[0],goal_offset_m=dx[1],plan_success=bool(valid and not failure),plan_failure=failure,
            raw_hash=digest(raw.tobytes()),interface_mismatch='Nav2 createPlan does not return expanded nodes' if m in NAMES else '')
        sett=dict(algorithm=NAMES.get(m,m),overrides=args,plugin_parameters=declared,
            global_radius_m=GLOBAL,grid_resolution_m=H,cache_key=k,
            adapter='snap endpoints within diagonal grid step, derive tangent for XY planners')
        result=Plan(raw,p,info,sett);self.cache[k]=result
        dump(self.root/(k+'.json'),dict(**info,settings=sett))
        return result
    def close(self):
        """Dispose plugin resources and terminate only this MATLAB worker."""
        self.mat.close()
        for host in (self.host,self.ctrl):
            if host:host.clear()
        self.host=None;self.ctrl=None
