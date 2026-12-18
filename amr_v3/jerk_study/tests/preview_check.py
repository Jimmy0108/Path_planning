"""Independent finite differences of the moving-reference cost for the J variant."""
import numpy as np
from amr_math import Horizon,Track
from control import Reference,dt
from motion import Preview
import json
from math import pi
cfg=json.load(open('configs/challenge.json'))['fixed']['G11J']
n=int(cfg['N'])
rng=np.random.default_rng(705513)
worst=0.
for _ in range(125):
    x,y,th=rng.uniform(-.1,.1,3)
    r=rng.uniform([.12,-.6],[.5,.6],(n,2))
    h=Horizon([x,y,th],[0.,0.,.05],r,.28,dt,.12,[8.,100.,cfg['Q_theta']],cfg['R'],cfg['S'],3.,1.2,False)
    u=rng.uniform(-.7,.7,n)
    feed=float(rng.uniform(-.75,.75))
    standard=h.objective(u)[0]
    h.feed=feed
    val,grad=h.objective(u)
    assert abs((val-standard)-cfg['R']*np.sum(feed**2-2*feed*u))<1e-10
    fd=np.array([(h.objective(u+d)[0]-h.objective(u-d)[0])/(2e-6) for d in np.eye(n)*1e-6])
    worst=max(worst,np.max(abs(grad-fd)))
assert worst<1e-6
p=np.c_[np.linspace(0,1.,21),np.zeros((21,2))]
f=Reference(p,[1.,0.,0.],.5)
controller=Preview('corrected_delta',dict(cfg,speed=.5))
q=(0.,0.,0.)
u,stats=controller.command(q,(.5,0.),f,f.track.project(q,.13),(.5,0.))
assert np.allclose(u,[.5,0.]) and stats[-1]=='converged' and abs(stats[-2])<1e-16
print('PASS moving reference, 125 feed-gradient checks, max error',worst,'and zero-error straight preview')
