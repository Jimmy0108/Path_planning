"""Native plugin integration tests. Virtual poses in m and rad, wall timings ms."""
import amr_nav as n, numpy as np, json
from plugins import params,NAMES
from pathlib import Path
h=n.Host(.05,.5,.70,3.)
a=np.zeros((140,200),np.uint8);a[:5]=254;a[-5:]=254;a[:,:5]=254;a[:,-5:]=254
for k in NAMES:
    print(k,flush=True)
    local=k in ('DWB','MPPI','RPP')
    runs=[]
    for seed in ([401,401,402] if k=='MPPI' else [401]):
        pars=params(k)
        actual=h.setup(NAMES[k],local,pars,a,0.,0.,seed)
        assert not set(pars)-set(actual), set(pars)-set(actual)
        Path(f'logs/params_{k}.json').write_text(json.dumps(actual,indent=2))
        if not local:
            p,t=h.plan([1.025,2.025,0],[6.025,4.025,0])
            print(len(p),p[:2],p[-2:],t)
            assert len(p)>2
            if k=='Smac2D': print('max cell offset',np.abs((np.array(p)[:,:2]-.025)/.05-np.round((np.array(p)[:,:2]-.025)/.05)).max())
        else:
            h.reference([[1+i*.05,2,0] for i in range(120)])
            u=[0.,0.]; cmds=[]
            for i in range(15):
                v,w,t=h.command([1+i*.01,2.05,0],u)
                u=[v,w];cmds.append([v,w,t])
            print(cmds[:1],cmds[-1])
            runs.append(np.array(cmds)[:,:2])
            assert np.isfinite(runs[-1]).all() and np.max(runs[-1][:,0])>.01
    if len(runs)==3:
        print('seed test same, different',np.max(abs(runs[0]-runs[1])),np.max(abs(runs[0]-runs[2])))
h.clear()
del h
n.shutdown()
