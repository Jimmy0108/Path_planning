"""Proposed observer, command governor, and preview controller. All inputs SI, rad."""
from math import atan2,cos,sin,sqrt,copysign,exp,hypot
from bisect import bisect_left
from control import F,M,dt,A,V,B,R,PIDMPC,allocate,clip,wrap
import amr_math

class Observer:
    """Propagate command odometry, correct exactly once per distinct timestamp."""
    def __init__(self,cfg):
        """Gains in [0,1]. No access to hidden wheel slip or true pose."""
        self.kp=cfg.get('pos_gain',.075)
        self.kh=cfg.get('heading_gain',.12)
        self.kx=cfg.get('long_gain',.35)
        self.index=None
        self.anchor=None
        self.drive=[]
        self.adaptive=cfg.get('adapt_scale',False)
        self.scale=1.
        self.measured=self.expected=.50  # prior distance, m
    def tick(self,z,stamp):
        """Delayed observation (m,m,rad), sample index -> current pose (m,m,rad)."""
        if self.index is None:
            self.index=stamp
            self.anchor=z
        elif stamp>self.index:
            p=self.anchor
            travel=0.
            for i in range(self.index,stamp):
                p=amr_math.flow(p,self.drive[i],dt*self.scale)
                travel+=self.drive[i][0]*dt
            c,s=cos(p[2]),sin(p[2])
            dx,dy=z[0]-p[0],z[1]-p[1]
            along=self.kx*(c*dx+s*dy)
            across=self.kp*(-s*dx+c*dy)
            if self.adaptive and travel>=.004:
                self.measured+=self.scale*travel+along
                self.expected+=travel
                self.scale=clip(self.measured/self.expected,.88,1.02)
            self.anchor=(p[0]+c*along-s*across,p[1]+s*along+c*across,
                         wrap(p[2]+self.kh*wrap(z[2]-p[2])))
            self.index=stamp
        else:
            assert stamp==self.index
        p=self.anchor
        for i in range(stamp,len(self.drive)):
            p=amr_math.flow(p,self.drive[i],dt*self.scale)
        return p
    def move(self,u):
        """Append predicted wheel-centre twist (m/s, rad/s) for this interval."""
        self.drive.append(u)

def slew(error,previous,limit,jerk,gain):
    """Velocity error m/s or rad/s, last acceleration, limits, 1/s -> acceleration."""
    # Leave enough velocity difference to ramp acceleration back to zero.
    d=abs(error)
    rate=min(limit,gain*d,(sqrt((jerk*dt)**2+8*jerk*d)-jerk*dt)*.5)
    return clip(clip(copysign(rate,error),previous-jerk*dt,previous+jerk*dt),-limit,limit)

class Governor:
    """Shape predicted actuator increments, leaving the simulator actuator unchanged."""
    def __init__(self,cfg,tau):
        """Nominal time constant s. Comfort bounds are below hard actuator limits."""
        self.jv=cfg.get('jv',2.4)
        self.jw=cfg.get('jw',22.)
        self.gv=cfg.get('gv',5.)
        self.gw=cfg.get('gw',7.)
        self.av=cfg.get('av',.64)
        self.aw=cfg.get('aw',1.90)
        self.beta=1-exp(-dt/tau) if tau else 1.
        self.tau=tau
        self.prev=(0.,0.)
        self.a=(0.,0.)
    def command(self,cmd,stage):
        """Target (m/s,rad/s), phase string -> requested twist. Stop has priority."""
        if stage not in ('track','dock'):
            return cmd
        v,w=self.prev
        a=slew(cmd[0]-v,self.a[0],self.av,self.jv,self.gv)
        b=slew(cmd[1]-w,self.a[1],self.aw,self.jw,self.gw)
        # Preserve steering authority in turns while sharing the wheel-rate limit.
        budget=max(0.,.76-abs(b)*B)
        a=clip(a,-budget,budget)
        vreq=clip(v+a*dt/self.beta,0.,V['v_max_mps'])
        wreq=clip(w+b*dt/self.beta,-A['omega_max_radps'],A['omega_max_radps'])
        # Respect the coupled wheel speed bound also on the inverse input.
        vreq=min(vreq,R*A['wheel_speed_radps']-B*abs(wreq))
        return (vreq,wreq)
    def advance(self,request,stage):
        """Previous request -> predicted drive twist (m/s, rad/s) without truth."""
        u=allocate(self.prev,request,self.tau if stage in ('track','dock') else 0.)[0]
        self.a=((u[0]-self.prev[0])/dt,(u[1]-self.prev[1])/dt)
        self.prev=u
        return u

class Dock:
    """Experimental final approach, available identically on comparator groups."""
    def __init__(self,cfg):
        """Distance m, steering gain 1/s and yaw error rad."""
        self.config=cfg
        self.park=False
    def ready(self,d,yaw,u):
        """Estimated distance m, yaw rad and predicted motor twist -> stop request."""
        return d<=.041 and abs(yaw)<=self.config.get('inner_yaw',.006) and abs(u[0])<.011 and abs(u[1])<.030
    def target(self,ref,q,s):
        """Path, pose [m,m,rad], progress m -> (m/s, rad/s) or None outside dock."""
        dx=ref.goal[0]-q[0];dy=ref.goal[1]-q[1]
        d=hypot(dx,dy)
        if d>=F['terminal_radius_m'] or ref.length-s>=.55:return None
        yaw=wrap(ref.goal[2]-q[2])
        alpha=wrap(atan2(dy,dx)-q[2])
        if d<self.config.get('park_m',.048):self.park=True
        if d>.055:self.park=False
        if self.park:
            mag=min(.94,3.8*abs(yaw),max(0.,sqrt(2.9*abs(yaw)+.035)-.187))
            return (0.,copysign(mag,yaw))
        # Approach under the same actuator, decelerate before the position switch.
        v=min(self.config.get('approach_v',.33),
              max(0.,self.config.get('approach_k',2.42)*(d-self.config.get('offset_m',.018))))*max(0.,cos(alpha))**3
        blend=clip((.125-d)/.070,0.,1.) if abs(yaw)<.16 else 0.
        angular=(1-blend)*clip(3*alpha,-.8,.8)+blend*clip(2.8*yaw,-.65,.65)
        return (v if abs(alpha)<.8 else 0.,angular)

class Window:
    """Pass a contiguous, full-resolution prefix ahead to the native 20 Hz RPP."""
    def __init__(self,ref,path,cfg):
        """Ascending arclength m, path (m,m,rad) and preview m."""
        self.s=ref.track.s
        self.path=path.tolist()
        assert len(self.s)==len(path)
        self.end=-1.
        self.start=0.
        self.span=cfg.get('window_m',1.45)
        self.renew=max(.86,cfg.get('lookahead',.60)+.15)
        assert self.span>self.renew+.1
    def update(self,host,s):
        """Refresh before the lookahead or approach range reaches the cut, m."""
        if self.start<=s and (self.end==self.s[-1] or self.end>=s+self.renew):return
        i=max(0,bisect_left(self.s,s-.16)-1)
        j=min(len(self.s),bisect_left(self.s,s+self.span)+1)
        host.reference(self.path[i:j])
        self.start=self.s[i]
        self.end=self.s[j-1]

class Preview(PIDMPC):
    """Corrected nonlinear MPC with moving reference, RPP bias and PID speed."""
    def __init__(self,variant,adjust):
        """Proposed SI coefficients. Horizon in samples."""
        assert variant=='corrected_delta'
        super().__init__(variant,adjust)
        self.speed=adjust['speed']
        self.alpha=dt/(dt+adjust.get('filter_s',.10))
        self.smoothed=None
        self.chord=adjust.get('chord',.09)
        self.align=adjust.get('align',.23)
        self.feed=adjust.get('guide_gain',1.)
    def command(self,q,last,ref,proj,guide=None):
        """Pose m/m/rad and nominal motor twist -> target m/s, rad/s and diagnostics."""
        s,x,y,theta,_=proj
        cfg=self.cfg
        target=clip(guide[0],0.,self.speed)
        theta=ref.track.heading(s,self.chord)
        # Align before accelerating into a large initial heading error.
        if s<.16 and abs(wrap(theta-q[2]))>self.align:target=0.
        if self.smoothed is None or target==0.:self.smoothed=target
        self.smoothed+=self.alpha*(target-self.smoothed)
        vel=self.smoothed
        ev=vel-last[0]
        if self.error is not None:
            self.derivative+=dt/(cfg['derivative_tau_s']+dt)*((ev-self.error)/dt-self.derivative)
        self.error=ev
        bound=cfg['integral_contribution_max_mps']
        i=clip(self.integral+cfg['Ki']*dt*ev,-bound,bound)
        u=vel+cfg['Kp']*ev+i+cfg['Kd']*self.derivative
        if (0<=u<=self.speed) or (u<0<ev) or (u>self.speed and ev<0):self.integral=i
        if target==0.:self.integral=0.
        vc=clip(u,0.,self.speed) if target>0 else 0.
        # Reference follows expected actuator travel, including startup. Hold
        # speed across the short horizon and differentiate the moving tangent.
        pv=clip(last[0]+clip(vc-last[0],-.64*dt,.64*dt),0.,self.speed)
        h=self.chord
        ang=ref.track.heading
        refs=[]
        ph=theta
        for _ in range(self.n):
            sn=min(ref.length,s+dt*pv)
            t=ang(sn,h)
            refs.append(((sn-s)/dt,wrap(t-ph)/dt))
            ph=t
            s=sn
        model=amr_math.Horizon(q,[x,y,theta],refs,pv,dt,last[1],
           [cfg['Q_x'],cfg['Q_y'],cfg['Q_theta']],cfg['R'],cfg['S'],cfg['terminal_scale'],
           A['omega_max_radps'],False)
        model.feed=self.feed*guide[1]+(1-self.feed)*refs[0][1]
        seq,obj,it,res,stat=model.solve(self.u,int(cfg['iterations']),cfg['tolerance'])
        self.u=seq[1:]+seq[-1:]
        return (vc,seq[0]),(it,res,obj,stat)

