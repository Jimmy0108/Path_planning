"""Offline. Check command replay, causality and limit invariants in SI and rad."""
from motion import Observer,Governor,Window,Preview,slew
import numpy as np
import amr_math
from control import dt,inverse,stop_time,allocate,A,V,Reference
from math import pi

def observer_check():
    """Replay 2,000 delayed poses (m,m,rad), including wrap and repeated stamps."""
    p=[(.2,-1.,pi-.02)]
    f=Observer({})
    for i in range(2000):
        stamp=max(f.index or 0,i-2-(i%11==0))
        z=p[stamp]
        original=f.anchor
        repeated=f.index==stamp
        ret=f.tick(z,stamp)
        if repeated:assert f.anchor==original
        assert np.allclose(ret,p[i],atol=1e-11,rtol=0)
        u=(.41,.6 if i%9 else -.34)
        f.move(u)
        p.append(amr_math.flow(p[-1],u,dt))
    # Duplicate observations must never be counted as a second correction.
    f=Observer({})
    f.tick((0.,0.,pi-.002),0);f.move((0.,0.))
    q=f.tick((.1,.1,-pi+.002),1);f.move((0.,0.))
    assert abs(q[2]-pi)<.01 and np.allclose(q,f.tick((9.,9.,0.),1))
    print('PASS delayed observations and repeated stamps')
def governor_check():
    """Exercise 20,000 demands (m/s,rad/s), safety overrides and rate bounds."""
    rng=np.random.default_rng(6204)
    for tau in [0.,.2]:
        g=Governor({},tau)
        u=(0.,0.)
        for i in range(10000):
            mode='dock' if i%3 else 'track'
            cmd=rng.uniform([0.,-1.2],[.5,1.2])
            if i%211==0:
                mode='yield';cmd=(0.,0.)
            req=g.command(cmd,mode)
            if mode=='yield':assert req==cmd
            pred=g.advance(req,mode)
            v=allocate(u,req,0. if mode=='yield' else tau)[0]
            assert v==pred
            assert stop_time(v[0]-u[0],v[1]-u[1])<=dt+1e-10
            assert max(abs(x) for x in inverse(*v))<=A['wheel_speed_radps']+1e-9
            assert 0<=v[0]<=V['v_max_mps']+1e-9
            u=v
        g=Governor({},tau)
        seq=[0.,0.]
        for _ in range(120):
            req=g.command((.5,0.),'track')
            seq.append(g.advance(req,'track')[0])
        assert abs(seq[-1]-.5)<1e-8
        assert np.max(abs(np.diff(seq,2)))/dt**2<=g.jv+1e-7
    print('PASS governor, ideal and lagged actuators, immediate yield')
def window_check():
    """Check contiguous path samples (m), lookahead support and final pose retention."""
    class Recorder:
        def reference(self,p):
            """Record the received [x m,y m,yaw rad] sequence."""
            self.p=p
    ref=np.c_[np.arange(201)*.05,np.zeros((201,2))]
    f=Reference(ref,[10.,0.,0.],.5)
    w=Window(f,ref,{'window_m':1.35,'lookahead':.70})
    r=Recorder()
    for x in np.linspace(0.,10.,500):
        w.update(r,x)
        assert abs(np.diff(np.array(r.p)[:,0])-.05).max()<1e-9
        assert r.p[0][0]<=x and r.p[-1][0]+1e-8>=min(10.,x+w.renew)
    assert r.p[-1]==list(ref[-1])
    print('PASS contiguous 5 cm RPP samples, terminal support')
def adaptation_check():
    """Recover a constant scale on a straight 10 m sequence and bound stopping."""
    from motion import Dock
    f=Observer({'adapt_scale':True})
    for i in range(500):
        j=max(0,i-2)
        x=f.tick((.96*.4*dt*j,0.,0.),j)
        f.move((.4,0.))
    assert abs(f.scale-.96)<.003 and abs(x[0]-.96*.4*dt*499)<.001
    d=Dock({})
    assert not d.ready(.01,.0,(.1,0.))
    assert not d.ready(.042,.0,(0.,0.))
    assert not d.ready(.01,.01,(0.,0.))
    assert d.ready(.01,.003,(.004,.01))
    print('PASS causal travel scale and precise dock acceptance')
if __name__=='__main__':
    observer_check();governor_check();window_check();adaptation_check()

