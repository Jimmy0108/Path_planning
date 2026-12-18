"""S0-S3 independent post-processing. Metres, radians, curvature in 1/m, latency ms."""
import numpy as np
from scipy.interpolate import BSpline
from time import perf_counter
from plugins import CFG,A
from planning import length,validate,RADIUS
from storage import digest
S=CFG['smoothing']
def arc(xy):
    """Cumulative polyline distances m."""
    return np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy[:,:2],axis=0),axis=1))]
def points(xy,spacing):
    """Equidistant controls in m, inclusive endpoints, at least four points."""
    grid=arc(xy)
    t=np.linspace(0,grid[-1],max(4,int(np.ceil(grid[-1]/spacing))+1))
    return np.column_stack([np.interp(t,grid,v) for v in xy[:,:2].T])
def heading(xy,goal):
    """Sample directions by central chords, preserving requested final yaw rad."""
    d=np.gradient(xy,axis=0)
    yaw=np.arctan2(d[:,1],d[:,0]);yaw[-1]=goal[2]
    return np.column_stack((xy,yaw))
def shortcut(w,xy):
    """Greedy line of sight up to a metric horizon, retaining safe polygon sweeps."""
    g=arc(xy);out=[xy[0]];i=0
    while i<len(xy)-1:
        j=max(i+1,np.searchsorted(g,g[i]+S['shortcut_max_m'],side='right')-1)
        while j>i+1:
            d=xy[j]-xy[i];theta=np.arctan2(d[1],d[0])
            if w.geometry.path_gap([[*xy[i],theta],[*xy[j],theta]])[0]>=A['d_safe_m']+.025:break
            j-=1
        out.append(xy[j]);i=j
    return np.array(out)
def bspline(w,c):
    """Clamped uniform cubic B-spline, controls m -> [x y yaw] and peak analytic curvature 1/m."""
    knots=np.r_[np.zeros(3),np.linspace(0,1,len(c)-2),np.ones(3)]
    b=BSpline(knots,c,3)
    # Upper bound on derivative via the convex hull of derivative controls.
    d=b.derivative()
    n=int(np.ceil(np.max(np.linalg.norm(d.c,axis=1))/S['sample_step_m']))
    t=np.linspace(0,1,max(n,10)+1); z=b(t)
    vel=d(t);acc=b(t,nu=2);speed=np.linalg.norm(vel,axis=1)
    kappa=abs(vel[:,0]*acc[:,1]-vel[:,1]*acc[:,0])/np.maximum(speed,1e-12)**3
    return heading(z,w.goal),float(max(kappa)) if min(speed)>1e-6 else np.inf
def metrics(p):
    """Sampled polyline geometry on a common 0.10 m grid; exclude in-place spins."""
    xy=points(p,.1);d=np.diff(xy,axis=0);ds=np.linalg.norm(d,axis=1)
    yaw=np.unwrap(np.arctan2(d[:,1],d[:,0]))
    return dict(length_m=length(p),curvature_peak_per_m=max(abs(np.diff(yaw))/np.maximum((ds[1:]+ds[:-1])*.5,1e-8)),
                turn_total_rad=sum(abs(np.diff(yaw))),start_tangent_rad=yaw[0],end_tangent_rad=(yaw[-1]+np.pi)%(2*np.pi)-np.pi)
def candidates(w,raw,variant):
    """Generate finite S3 constrained candidates or a single S1/S2 cubic, controls in m."""
    xy=raw[:,0:2]
    xy=xy[np.r_[True,np.linalg.norm(np.diff(xy,axis=0),axis=1)>1e-7]]
    if variant in ['S1','S2']:
        if variant=='S2':xy=shortcut(w,xy)
        yield points(xy,S['control_spacing_m'])
    elif variant=='S3':
        # Projected Laplacian relaxations within a 0.35 m tube. Neither
        # sample safety nor the curvature constraints are relaxed for scoring.
        for spacing in (.30,.50,.75):
            base=points(xy,spacing);c=base.copy()
            for i in range(13):
                if i in (0,3,7,12):yield c.copy()
                d=c.copy()
                d[1:-1]=.5*c[1:-1]+.25*(c[:-2]+c[2:])
                offset=d-base
                c=base+offset*np.minimum(1.,.35/np.maximum(1e-12,np.linalg.norm(offset,axis=1,keepdims=True)))
    else:raise ValueError(variant)
def smooth(w,plan,variant):
    """Run S0-S3 and return validated poses, metrics and full candidate audit."""
    start=perf_counter();record=[];p=plan.path;info=plan.info
    result=dict(smoother=variant,fallback=False,fallback_reason='',candidate_success=False,
                candidate_attempted=False,raw_reference_hash=digest(p.tobytes()))
    if not info['plan_success']:
        result.update(smooth_ms=0.,length_m=None,clearance_lower_m=None,clearance_sampled_m=None,
                      fallback_reason='upstream_invalid')
        return np.empty((0,3)),result,record
    choice=None;score=np.inf
    if variant!='S0':
        result['candidate_attempted']=True
        for c in candidates(w,p,variant):
            trial,kappa=bspline(w,c)
            lower,sampled,ok,why=validate(w,trial)
            if ok and (not np.isfinite(kappa) or (variant=='S3' and kappa>S['curvature_cap_per_m'])):
                ok=False;why='curvature_cap'
            val=length(trial)+.15*kappa
            record.append(dict(controls_m=c,valid=ok,reason=why,peak_kappa=kappa,lower_m=lower,
                               sampled_m=sampled,length_m=length(trial),objective=val))
            if ok and val<score:
                score=val;choice=(trial,lower,sampled,kappa,len(record)-1)
    result['candidate_success']=bool(choice is not None or variant=='S0')
    if choice is None:
        lower,sampled=info['raw_clearance_lower_m'],info['raw_clearance_sampled_m']
        result['fallback']=bool(record)
        if record:result['fallback_reason']='|'.join(sorted(set(r['reason'] for r in record)))
    else:
        p,lower,sampled,result['spline_peak_per_m'],result['candidate_index']=choice
    result.update(smooth_ms=1000*(perf_counter()-start),clearance_lower_m=lower,
                  clearance_sampled_m=sampled,**metrics(p))
    return p,result,record
