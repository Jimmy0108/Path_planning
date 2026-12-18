"""Independent offline checks of the equations used by the deployed simulation kernels."""
from math import pi,sin,cos,atan2
import numpy as np
from amr_math import Horizon

def arc(q,v,w,dt):
    """Pose [m,m,rad] after constant [m/s, rad/s] for dt s. dt can be negative."""
    d=v*dt*np.sinc(.5*w*dt/pi)
    return q+np.array([d*cos(q[2]+.5*w*dt),d*sin(q[2]+.5*w*dt),w*dt])

def body(q,p):
    """Independent world displacement projected onto heading/left axes, m,m,rad."""
    f=np.array([cos(q[2]),sin(q[2])]);diff=p-q
    return np.array([np.dot(diff[:2],f),np.cross(f,diff[:2]),atan2(sin(diff[2]),cos(diff[2]))])

def model(paper,q,target,v,vr,wr,dt=.05):
    """Horizon with test Q=I; positions m, angles rad, speeds m/s and rad/s, dt s."""
    return Horizon(q,target,[[vr,wr]]*2,v,dt,.23,[1.,1.,1.],.4,.5,3.,1.2,paper)

def verify():
    """Random exact-pose central differences vs C++ prediction rates in m/s,rad/s."""
    rng=np.random.default_rng(246810);worst=np.zeros(3);max_init=0.;dt=.05;h=1e-5
    for _ in range(2000):
        q,p=rng.uniform([-12,-10,-pi],[12,10,pi],(2,3))
        v,vr=rng.uniform(0,.8,2);w,wr=rng.uniform(-1.2,1.2,2)
        a=model(False,q,p,v,vr,wr);b=model(True,q,p,v,vr,wr)
        e=body(q,p)
        max_init=max(max_init,np.max(np.abs(a.initial-e)))
        before=body(arc(q,v,w,-h),arc(p,vr,wr,-h)); after=body(arc(q,v,w,h),arc(p,vr,wr,h))
        inc=after-before
        inc[2]=atan2(sin(inc[2]),cos(inc[2]))
        delta=np.asarray(a.predict(e,w,[vr,wr]))-e
        delta[2]=atan2(sin(delta[2]),cos(delta[2]))
        worst=np.maximum(worst,abs(delta/dt-inc/(2*h)))
        dx,dy=p[:2]-q[:2];c,s=cos(q[2]),sin(q[2])
        literal=np.array([dx*c-dy*s,dx*s+dy*c,e[2]])
        assert np.max(abs(literal-b.initial))<1e-12
        exp=literal+dt*np.array([v*cos(e[2]),v*sin(e[2]),w])
        assert np.max(abs(exp-b.predict(literal,w,[vr,wr])))<1e-12
        assert np.max(abs(exp-b.predict(literal,w,[vr+.2,wr-.3])))<1e-12
        zero_corr=a.predict([0,0,0],w,[v,w])
        assert np.max(abs(np.asarray(zero_corr)))<1e-13
    assert max(worst)<2e-8 and max_init<1e-12
    print('Offline, Proposed, 2000 exact-arc finite differences. Max initial absolute error m,rad',max_init)
    print('Maximum derivative errors [m/s,m/s,rad/s]',*worst)
    # At a heading near pi, the wrap step must not cause a long rotation.
    q=np.array([0.,0.,pi-.001]);p=np.array([0.,0.,-pi+.002])
    a=model(False,q,p,0,0,-.5);assert abs(a.initial[2]-.003)<1e-12
    assert abs(a.predict([0.,0.,pi-.001],-.3,[0.,.2])[2]+pi-.024)<1e-12
    # Exact independent 2-step costs, not an invocation of the rollout for expected values.
    # v = v_r = omega_r = 0. Conditional literal excludes omega0 effort, includes omega2=0.
    q=np.zeros(3);u0,u1=.4,-.8
    for paper in [True,False]:
        h=model(paper,q,q,0,0,0)
        e1=dt*u0;e2=dt*(u0+u1)
        if paper:target=e1**2+4*e2**2+.4*u1*u1
        else:target=e1**2+3*e2**2+.4*(u0*u0+u1*u1)+.5*((u0-.23)**2+(u1-u0)**2)
        J=h.objective([u0,u1])[0]
        assert abs(J-target)<1e-13
        print('Reproduced conditional literal' if paper else 'Proposed corrected','2-step cost',J)
    print('Eq32/33 signs, moving reference translation and rotation, branch wrap, Eq34 indexing PASS')
if __name__=='__main__':verify()
