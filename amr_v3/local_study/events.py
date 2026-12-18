"""Truth and event layers for kinematic simulation. Geometry m, time s, angle rad."""
import numpy as np
from math import hypot,sqrt,cos,sin
from plugins import A,C,W
from planning import H,LOCAL,cost_bytes
from control import CTRL,dt
import amr_math
E=CTRL['events']
DOOR_RECT=[7.4,4.1,7.65,5.9]
class Truth:
    """Analytic constant-velocity obstacle truth. Closed door remains a rectangle."""
    def __init__(self,w,seed,scenario):
        self.w=w;self.scenario=scenario
        self.signal_type='elevator_floor_and_door' if seed%2 else 'LoRa_arrival_and_door'
        rng=np.random.default_rng(10000+seed);self.tracks=[]
        self.open_s=None;self.door=w.id=='Door'
        if w.id=='M6':
            for ix,x in enumerate([5.2,6.65]):
                # Stagger crossing times on either side of nominal arrival.
                tc=(x-w.start[0])/.45+rng.uniform(-1.6,2.0)
                y=.65 if ix==0 else w.height-.65
                self.tracks.append([x+rng.uniform(-.18,.18),y,.27,0.,(5-y)/tc])
        if scenario=='blocked_lane':self.tracks=[[6.,5.,.23,0.,0.]]
        if w.id=='Crowd':
            # People move along separate lanes on the two bypasses.
            for x,y,v in [(1.4,7.38,.21),(10.65,8.2,-.20),(2,8.95,.22),(10.4,1.85,-.27)]:
                self.tracks.append([x+rng.uniform(-.18,.18),y+rng.uniform(-.11,.11),.26,v,0.])
        if self.door:
            self.open_s=float(rng.uniform(E['door_min_s'],E['door_max_s']))
            self.lag=float(rng.uniform(.1,.55))
            self.closed_geo=amr_math.Geometry(A['length_m'],A['width_m'],W['sweep_step_m'],w.rects.tolist()+[DOOR_RECT])
            if scenario=='door_timeout':self.open_s=C['timeout_s']+1
    def description(self):
        """Serializable ground truth. Tracks [x0 y0 r vx vy] m and m/s."""
        return dict(tracks_m_m_radius_vx_vy=self.tracks,removal='remove when centre outside inner wall plus radius',
                    door_rect_m=DOOR_RECT if self.door else None,opening_s=self.open_s,
                    signal_delay_s=getattr(self,'lag',None),signal_type=self.signal_type if self.door else None,
                    intervention=self.scenario)
    def actors(self,t):
        """Current centres and velocities at t [s]."""
        out=[]
        for a,b,r,v,u in self.tracks:
            x=a+v*t;y=b+u*t
            if .2+r<x<self.w.width-.2-r and .2+r<y<self.w.height-.2-r:out.append((x,y,r,v,u))
        return out
    def closed(self,t):
        """Door status at t [s]."""
        return self.door and t<self.open_s
    def geometry(self,t):
        """Stationary geometry valid at t [s]."""
        return self.closed_geo if self.closed(t) else self.w.geometry
    def confirmation(self,t):
        """Return sensor validity, signal and real aperture at t [s]. No false opening accepted."""
        opened=not self.closed(t)
        stale=self.scenario=='door_stale' and t>=self.open_s
        delay=self.lag
        # Both message types carry target 2 in this synthetic scenario.
        # Before the doors open there is a spurious, correctly addressed pulse.
        address=2 if t>=self.open_s+delay or self.open_s-1.6<t<self.open_s-.7 else 1
        if self.signal_type=='elevator_floor_and_door':
            signal=address==2
        else:
            packet=dict(station=address,valid_crc=True)
            signal=packet['valid_crc'] and packet['station']==2
        if self.scenario=='door_timeout':signal=False
        age=.5 if stale else .025
        return age<=E['stale_after_s'],signal,opened
    def crop(self,observed,t,actors):
        """Static map plus current observed dynamic cost bytes and metric origin."""
        grid,x,y=self.w.crop(observed)
        if actors or self.closed(t):
            grid=grid.copy()
            rows,cols=grid.shape
            xx=x+(np.arange(cols)+.5)*H; yy=y+(np.arange(rows)+.5)*H
            if self.closed(t):
                a,b,c,d=DOOR_RECT
                dist=np.hypot(np.maximum(0,np.maximum(a-xx,xx-c)),np.maximum(0,np.maximum(b-yy,yy-d))[:,None])
                np.maximum(grid,cost_bytes(dist,LOCAL,W['local_cost_decay'],W['local_soft_extent_m'],False),out=grid)
            for X,Y,r,_,_ in actors:
                h=LOCAL+r+W['local_soft_extent_m']
                i,j=np.searchsorted(xx,[X-h,X+h]);k,l=np.searchsorted(yy,[Y-h,Y+h])
                if j<=i or l<=k:continue
                dist=np.maximum(0.,np.hypot(xx[i:j]-X,yy[k:l,None]-Y)-r)
                sub=grid[k:l,i:j]
                np.maximum(sub,cost_bytes(dist,LOCAL,W['local_cost_decay'],W['local_soft_extent_m'],False),out=sub)
        return grid,x,y
def conflict(ref,s,actors):
    """Common nominal yield policy; extrapolate measured velocities only, no future truth."""
    for i in range(1,int(E['yield_horizon_s']/.1)+1):
        t=i*.1
        x,y=ref.track.point(s+t*ref.speed)
        for a,b,r,v,u in actors:
            if hypot(a+v*t-x,b+u*t-y)<r+LOCAL+A['d_safe_m']+E['yield_buffer_m']:return True
    return False
def ttc(q,u,actors):
    """Constant translational velocities and enclosing discs only. Return seconds or NaN."""
    if not actors or abs(u[1])>.12:return np.nan
    t=np.inf
    for a,b,r,v,w in actors:
        dx,dy=a-q[0],b-q[1]
        vx,vy=v-u[0]*cos(q[2]),w-u[0]*sin(q[2])
        A2=vx*vx+vy*vy;B=dx*vx+dy*vy
        C2=dx*dx+dy*dy-(r+LOCAL)**2
        disc=B*B-A2*C2
        if C2<=0:return 0.
        if A2>1e-10 and B<0 and disc>=0:t=min(t,(-B-sqrt(disc))/A2)
    return t if np.isfinite(t) else np.nan
def entry_projection(K,pixel,depth,transform):
    """Eq.27 camera K and [u,v] pixels, depth m, extrinsic SE(3) -> map xyz m."""
    if not np.isfinite(depth) or depth<=0:raise ValueError('invalid depth')
    p=np.linalg.solve(K,[*pixel,1])*depth
    return (np.asarray(transform)@np.r_[p,1])[:3]
