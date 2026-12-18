"""Check SI, rad fixtures against independent MATLAB P1 functions and analytic cases."""
import numpy as np
from amr_math import Geometry,Track,Horizon,flow
from plugins import A,V
import math
def run():
    """Check C++ kernels against MATLAB. No data returned."""
    gaps=np.loadtxt('logs/gaps_matlab.csv',delimiter=',')
    err=max(abs(Geometry(A['length_m'],A['width_m'],.02,[r[3:7]]).gap(r[:3])-r[-1]) for r in gaps)
    assert err<1e-11
    print('Proposed Offline independent 256 polygons max error m',err)
    j=np.loadtxt('logs/costs_matlab.csv',delimiter=',')
    for i,paper in enumerate((True,False)):
        m=Horizon([1.2,2.3,.73],[1.4,2.2,1.2],[[.48,.31]]*12,.42,.05,.13,[3,21,5],.35,.2,3,1.2,paper)
        w=np.linspace(-.4,.5,12); cost,g=m.objective(w)
        delta=1e-6
        fd=np.array([(m.objective(w+d)[0]-m.objective(w-d)[0])/(2*delta) for d in np.eye(12)*delta])
        print('literal omega_N=0' if paper else 'corrected','cost',cost,'MATLAB diff',cost-j[i],'grad error',max(abs(g-fd)))
        assert abs(cost-j[i])<1e-10 and max(abs(g-fd))<1e-6
        u,val,n,res,stat=m.solve(w,60,.001)
        assert max(abs(np.array(u)))<=1.2 and val<=cost
        print('solver',n,res,stat)
    assert abs(flow([0,0,0],[1,1],math.pi/2)[1]-1)<1e-9
    a=Geometry(.8,.6,.02,[[.69,.69,.74,.74]])
    assert a.gap([0,0,0])>.3
    turn=Geometry(.8,.6,.02,[[.46,-.01,.47,.01]])
    assert turn.gap([0,0,0])>.05 and turn.sweep([0,0,0],[0,1],math.pi,[])[1]==0
    cross=Geometry(.8,.6,.02,[])
    assert cross.sweep([0,0,0],[0,0],1,[[0,-1,.02,0,2]])[1]==0
    assert abs(cross.sweep([0,0,0],[0,0],.5,[[0,1,.2,0,0]])[0]-.5)<1e-11
    ref=Track([[0.,0.],[0.,0.],[1.,1.],[1.,2.]])
    assert np.allclose(ref.project([.2,.4,0],.1),[.3*2**.5,.3,.3,math.pi/4,.1*2**.5])
    print('arc, sharp turn, moving disc, projection PASS')
if __name__=='__main__': run()
