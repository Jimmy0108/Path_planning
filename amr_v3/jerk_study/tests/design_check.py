"""Algorithm checks on analytical test functions with known sensitivities."""
import numpy as np
from designs import *
assert abs(sum(OPT['weights'].values())-1)<1e-10
for g in OPT['factors']:
    a=lhs(30,4,123)
    assert all(len(set(np.floor(t*30)))==30 for t in a.T)
    assert all(set(OPT["factors"][g])<=set(decode(g,t)) for t in a)
a,m=morris_design(10,4,6,1234);beta=np.array([0.,-3.,2.,.5])
rows=morris_result(a,a@beta,m,list('abcd'),1234)
assert [r['factor'] for r in rows]==['b','c','d','a']
assert np.allclose([r['mu'] for r in rows],[-3,2,.5,0])
x=sobol_design(512,4,[1,2],321)
r=jansen_result(x@beta,512,['b','c'],123)
for k,y in zip(r,[9/13,4/13]):
    assert abs(k['S1']-y)<.02 and abs(k['ST']-y)<.02
print('Linear test',[(k['S1'],k['ST']) for k in r])
P=[dict(zip(OBJ,vals),feasible=i!=3,score=i,violation=int(i==3),X=[i/4,.2,.7,.6]) for i,vals in enumerate(
     [[1,3,3,1],[2,2,2,2],[2,3,3,2],[0,0,0,0]])]
fronts(P);assert [r['rank'] for r in P]==[0,0,1,2]
o=offspring(P,16,np.random.default_rng(123))
assert np.all((o>=0)&(o<=1)) and len(np.unique(o,axis=0))==16
print('LHS, Morris, Sobol, independent Pareto feasibility check PASS')
