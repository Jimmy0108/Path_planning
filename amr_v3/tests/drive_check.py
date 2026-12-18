"""Nominal and saturated SI twist validation, randomized drive tests."""
import numpy as np
from control import V,A,forward,inverse,allocate,dt,stop_time
rng=np.random.default_rng(300)
u=(0.,0.)
for i in range(10000):
    req=rng.uniform([-1,-4],[1.5,4])
    a,_,_,target=allocate(u,req,[0.,.2][i%2])
    assert 0<=a[0]<=V['v_max_mps']+1e-10 and abs(a[1])<=A['omega_max_radps']+1e-10
    assert max(np.abs(inverse(*a)))<=A['wheel_speed_radps']+1e-10
    assert stop_time(a[0]-u[0],a[1]-u[1])<=dt+1e-10
    assert np.allclose(forward(*inverse(*a)),a,atol=1e-12)
    u=a
# Step response below slew limits. Fit the discrete first-order pole v[k+1]/v[k].
seq=[0.]
for _ in range(20):
    v=allocate((seq[-1],0.),(.10,0.),.2)[0][0];seq.append(v)
r=.1-np.array(seq)
pole=r[1:]@r[:-1]/(r[:-1]@r[:-1]);tau=-dt/np.log(pole)
assert abs(tau-.2)<1e-10
np.savetxt('logs/synthetic_step.csv',np.c_[np.arange(len(seq))*dt,seq],delimiter=',',header='t_s,v_mps',comments='')
print('Proposed simulation, Offline. 10000 commands pass. Synthetic step fit tau_s',tau)
print('Wheel rate at straight v_max rad/s',inverse(.8,0))
print('Wheel rate request at simultaneous upper corner (before saturation)',inverse(.8,1.2))
