"""Control, reference profiles, differential-drive allocation. SI units and radians."""
from pathlib import Path
from math import sin,cos,hypot,sqrt,atan2,pi,exp,isfinite
import json
import numpy as np
import amr_math
from plugins import V,A,C
CTRL=json.loads(Path('configs/controller.json').read_text())
F=CTRL['profile'];M=CTRL['PID_MPC'];dt=C['dt_s']
B=V['track_m']/2;R=V['wheel_radius_m']
def clip(x,lo,hi):
    """Scalar clamp; all arguments have the same unit."""
    return min(hi,max(lo,x))
def wrap(a):
    """Angle in rad -> [-pi,pi) rad."""
    return (a+pi)%(2*pi)-pi
def inverse(v,w):
    """Vehicle twist m/s, rad/s -> right, left rad/s, positive forward."""
    return (v+B*w)/R,(v-B*w)/R
def forward(r,l):
    """Right, left rad/s -> v m/s, omega rad/s."""
    return R*(r+l)/2,R*(r-l)/(2*B)
def stop_time(v,w):
    """Minimum time s for a proportional ramp to zero, with all slew limits."""
    return max(abs(v)/A['accel_mps2'],abs(w)/A['alpha_radps2'],
               (abs(v)+B*abs(w))/(R*A['wheel_accel_radps2']))
def allocate(old,req,tau):
    """Previous and requested twist SI, response time s -> applied twist, flags, saturated target."""
    v,w=req
    if not (isfinite(v) and isfinite(w)):raise ValueError('nonfinite command')
    v=max(v,0.)
    scale=max(1.,v/V['v_max_mps'],abs(w)/A['omega_max_radps'],(v+B*abs(w))/(R*A['wheel_speed_radps']))
    v/=scale;w/=scale
    dv=v-old[0];dw=w-old[1]
    beta=1.-exp(-dt/tau) if tau>0 else 1.
    ramp=stop_time(dv,dw)
    alpha=min(beta,dt/max(ramp,1e-12))
    applied=(old[0]+alpha*dv,old[1]+alpha*dw)
    return applied,(scale>1+1e-9 or req[0]<0),alpha<beta-1e-9,(v,w)
class Reference:
    """Non-time-parametrized reference. Arc coordinates m, pose m,m,rad."""
    def __init__(self,path,goal,speed):
        self.track=amr_math.Track(path[:,:2].tolist()); self.length=self.track.s[-1]
        self.goal=goal;self.speed=speed;self.park=False
    def preview(self,s):
        """Return reference speed m/s and yaw rate rad/s, given progress m."""
        h=F['chord_half_m'];ds=F['curve_preview_m']
        now=self.track.heading(s,h)
        ahead=self.track.heading(min(s+ds,self.length),h)
        k=wrap(ahead-now)/ds
        vel=max(F['floor_speed_mps'],self.speed/(1+F['curvature_gain']*abs(k)))
        return min(vel,max(0.,(self.length-s)*1.4)),k*vel
    def docking(self,q,s,mode):
        """Common terminal action in m/s and rad/s, or None when the main controller owns the command."""
        dx=self.goal[0]-q[0];dy=self.goal[1]-q[1];d=hypot(dx,dy)
        yaw=wrap(self.goal[2]-q[2])
        if mode=='native':return None
        if d<F['terminal_radius_m'] and self.length-s<.55:
            if d<=F['brake_tolerance_m']:self.park=True
            if d>C['goal_m']:self.park=False
            if self.park:return (0.,clip(F['turn_proportional']*yaw,-.65,.65))
            alpha=wrap(atan2(dy,dx)-q[2])
            v=min(.22,d*F['position_proportional'])*max(0.,cos(alpha))**3
            return (v if abs(alpha)<.80 else 0.,clip(3*alpha,-.8,.8))
        if mode=='fixed' and s<.06:
            angle=wrap(self.track.heading(0,.20)-q[2])
            if abs(angle)>F['align_rad']:return (0.,clip(2.4*angle,-.8,.8))
        return None
class PIDMPC:
    """Separate paper-conditional and corrected heading predictors, SI."""
    def __init__(self,variant,adjust):
        self.literal=variant=='literal_omegaN0'
        assert variant in ('literal_omegaN0','corrected','corrected_delta')
        self.cfg={**M,**{k:v for k,v in adjust.items() if k in M}}
        if variant!='corrected_delta':self.cfg['S']=0.
        self.n=int(self.cfg['N']);self.u=[0.]*self.n;self.prev=0.;self.integral=0.
        self.derivative=0.;self.error=None
    def command(self,q,last,ref,proj,guide=None):
        """Observed pose, last actuator twist, path and projection -> (v,w), solver telemetry."""
        s,x,y,theta,_=proj; cfg=self.cfg
        vel,rate=ref.preview(s)
        if guide is not None:vel=max(0.,guide[0])
        terminal=hypot(q[0]-ref.goal[0],q[1]-ref.goal[1])<C['goal_m']
        if terminal:
            x,y,theta=ref.goal;vel=0.
        ev=vel-last[0]
        # Forward-rectangle integral, filtered backward difference, conditional
        # integration on saturation with contribution bound. Feed-forward v_ref.
        if self.error is not None:
            self.derivative+=dt/(cfg['derivative_tau_s']+dt)*((ev-self.error)/dt-self.derivative)
        self.error=ev
        bound=cfg['integral_contribution_max_mps']
        proposed=clip(self.integral+cfg['Ki']*dt*ev,-bound,bound)
        u=vel+cfg['Kp']*ev+proposed+cfg['Kd']*self.derivative
        if (0<=u<=V['v_max_mps']) or (u<0<ev) or (u>V['v_max_mps'] and ev<0):
            self.integral=proposed
        vc=clip(u,0.,V['v_max_mps'])
        if terminal:vc=0.
        refs=[];ph=theta
        for k in range(self.n):
            if terminal:
                refs.append((0.,0.));continue
            vr,_=ref.preview(s)
            if guide is not None:vr=min(vr,vel)
            s=min(ref.length,s+dt*vr)
            ang=ref.track.heading(s,F['chord_half_m'])
            refs.append((vr,wrap(ang-ph)/dt));ph=ang
        horizon=amr_math.Horizon(q,[x,y,theta],refs,vc,dt,last[1],
            [cfg['Q_x'],cfg['Q_y'],cfg['Q_theta']],cfg['R'],cfg['S'],cfg['terminal_scale'],
            A['omega_max_radps'],self.literal)
        if guide is not None and not terminal:horizon.feed=guide[1]
        seq,obj,it,res,stat=horizon.solve(self.u,int(cfg['iterations']),cfg['tolerance'])
        self.u=seq[1:]+seq[-1:]
        return (vc,seq[0]),(it,res,obj,stat)

