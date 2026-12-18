"""Additional safety checks for dynamic observations and reference adapters. SI, rad."""
import math
import numpy as np
from plugins import A,C,W
from control import stop_time,dt
from planning import LOCAL,H
from amr_math import flow

def dynamic_risk(geo,nextq,ground,command,actors):
    """Return true if the braking trajectory following a proposed tick could breach d_safe.
    Velocity is evaluated after each discrete proportional braking step. Extrapolate
    current observed disc velocities through braking and one further second at rest.
    """
    if not actors:return False
    stop=stop_time(*command);brake_ticks=int(math.ceil(stop/dt))
    duration=(brake_ticks+1)*dt+1.
    near=[]
    for x,y,r,vx,vy in actors:
        worst=LOCAL+A['d_safe_m']+r+abs(ground[0])*stop+duration*math.hypot(vx,vy)
        if math.hypot(x-nextq[0],y-nextq[1])<=worst:near.append((x,y,r,vx,vy))
    if not near:return False
    q=nextq
    for j in range(1,brake_ticks+2):
        f=max(0.,1.-j*dt/max(stop,1e-12))
        u=(ground[0]*f,ground[1]*f)
        obs=[(x+vx*dt*j,y+vy*dt*j,r,vx,vy) for x,y,r,vx,vy in near]
        horizon=dt if j<=brake_ticks else 1.
        if geo.sweep(q,u,horizon,obs)[2]<A['d_safe_m']:return True
        q=flow(q,u,horizon)
    return False

def circle_guard(w,p):
    """Conservative centre-disc support test on a smoothed polyline, m.
    Each segment is sampled at <= h/2. A bound accounts for grid and sample offsets.
    This optional post-hoc comparison is separate from S0-S3.
    """
    d=np.diff(p[:,:2],axis=0)
    n=np.maximum(1,np.ceil(np.linalg.norm(d,axis=1)/(H*.5)).astype(int))
    edge=np.repeat(np.arange(len(n)),n)
    f=(np.arange(len(edge))-np.repeat(n.cumsum()-n,n))/n[edge]
    xy=np.vstack([p[edge,:2]+d[edge]*f[:,None],p[-1,:2]])
    r,c=np.floor(xy[:,::-1]/H).astype(int).T
    if min(r.min(),c.min())<0 or r.max()>=w.L.shape[0] or c.max()>=w.L.shape[1]:return False
    delta=np.linalg.norm(xy-(np.column_stack([c,r])+.5)*H,axis=1)
    return bool(np.min(w.a['dcell'][r,c]-delta-H*.25)>=LOCAL+A['d_safe_m'])

