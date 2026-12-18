"""Local path selection in metres, seconds and radians."""
import numpy as np
from math import hypot,cos,sin
from control import Reference,F,wrap
from planning import H,LOCAL
from plugins import A
from events import conflict,E

class Detour:
    """Commit to a validated bypass and recheck the conflict policy each tick."""
    def __init__(self):
        self.active=None
        self.retry=0.
        self.count=0
    def select(self,base,obs,s,seen,t,truth,events):
        """Observed pose m/rad, actors m and m/s -> selected reference and wait flag."""
        ref=self.active or base
        pos=ref.track.project(obs,F['chord_half_m'])[0] if self.active else s
        if not seen or not conflict(ref,pos,seen):return ref,False
        if self.active or t<self.retry:return ref,True
        self.retry=t+.4
        # Predict moving discs with observed constant velocities only. Rejoin the
        # centreline after a smooth lateral excursion. No access to future truth.
        L=min(5.,base.length-s)
        if L<3.5:return base,True
        u=np.linspace(0,L,int(np.ceil(L/.05))+1)
        xy=np.array([base.track.point(s+h) for h in u])
        a=np.unwrap([base.track.heading(s+h,.13) for h in u])
        normal=np.c_[-np.sin(a),np.cos(a)]
        start=np.dot(np.array(obs[:2])-xy[0],normal[0])
        e=wrap(obs[2]-a[0])
        if abs(e)>.55:return base,True
        def blend(z):
            """Unit quintic ramp with zero endpoint velocity and acceleration."""
            z=np.clip(z,0,1);return z**3*(10-15*z+6*z*z)
        ramp=blend(u/1.75)
        grid,x0,y0=truth.crop(obs,t,seen)
        options=[];checks=[]
        for offset in [-1.15,-.95,-.75,-.45,.45,.75,.95,1.15]:
            lateral=(start+np.tan(e)*u)*(1-ramp)+offset*ramp*blend((L-u)/1.75)
            p=xy+normal*lateral[:,None];p[0]=obs[:2]
            diff=np.diff(p,axis=0);ds=np.linalg.norm(diff,axis=1)
            if min(ds)<1e-6:continue
            ang=np.unwrap(np.arctan2(diff[:,1],diff[:,0]))
            curvature=np.abs(np.diff(ang))/ds[1:]
            if max(curvature)>2.4:continue
            pose=np.c_[p,np.r_[ang,a[-1]]]
            gap=truth.w.geometry.path_gap([obs,*pose.tolist()])[0]
            if gap<A['d_safe_m']:continue
            # Conservative disk envelope and relative-motion interpolation bound.
            times=np.r_[0,ds.cumsum()]/base.speed
            dyn=min(np.min(np.hypot(p[:,0]-x-v*times,p[:,1]-y-w*times))-r-LOCAL
                    -.5*max(ds)*(1+hypot(v,w)/base.speed) for x,y,r,v,w in seen)
            if dyn<A["d_safe_m"]+E["yield_buffer_m"]:continue
            ix,iy=np.floor((p-[x0,y0])/H).astype(int).T
            valid=(ix>=0)&(iy>=0)&(ix<grid.shape[1])&(iy<grid.shape[0])
            cost=grid[iy[valid],ix[valid]].mean()/254
            J=abs(offset)+cost*2+ds.sum()/L+.25*max(curvature)+.25/(min(gap,dyn)+.05)+abs(wrap(ang[0]-obs[2]))
            checks.append([offset,J,gap,dyn]);options.append((J,offset,p))
        events.append(dict(t_s=t,state='CHECK',admissible=checks))
        if not options:return base,True
        J,off,p=min(options,key=lambda x:x[0])
        rest=np.array([base.track.point(h) for h in np.arange(s+L+.05,base.length,.05)]+[base.goal[:2]])
        self.xy=np.vstack((p,rest))
        self.active=Reference(self.xy,base.goal,base.speed)
        self.count+=1
        events.append(dict(t_s=t,state='DETOUR',offset_m=off,cost=J,path_xy_m=p))
        return self.active,False

class Predictive(Detour):
    """Delay departure for sustained oncoming conflicts, bypass local blockages."""
    def __init__(self):
        """Time in s, path samples in metres."""
        super().__init__()
        self.departed=False
        self.recheck=0.
    def select(self,base,obs,s,seen,t,truth,events):
        """Use only observed discs (m,m/s) and planned centreline (m)."""
        if not self.departed and s<.1:
            if t<self.recheck:return base,True
            u=np.arange(.1,base.length,.1)
            xy=np.array([base.track.point(h) for h in u])
            tangent=np.gradient(xy,axis=0)/.1
            for x,y,r,v,w in seen:
                speed=hypot(v,w)
                if speed<.03:continue
                for factor in (.72,.86,1.):
                    times=u/(base.speed*factor)+.7
                    gap=np.hypot(x+v*times-xy[:,0],y+w*times-xy[:,1])
                    if np.any((gap<LOCAL+r+A['d_safe_m']+.28)&
                              (tangent[:,0]*v+tangent[:,1]*w<-.58*speed)):
                        self.recheck=t+.4
                        events.append(dict(t_s=t,state='HOLD_ONCOMING'))
                        return base,True
        self.departed=True
        return super().select(base,obs,s,seen,t,truth,events)
