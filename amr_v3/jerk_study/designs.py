"""Independent design, sensitivity and search kernels. x is in [0,1]^d."""
import json
from pathlib import Path
import numpy as np
from scipy.stats import qmc
from scipy.special import logsumexp
OPT=json.loads(Path('configs/optimization.json').read_text())
extension=json.loads(Path('configs/challenge.json').read_text())
OPT['extension']=extension
OPT['factors'].update(extension['factors'])
BUD=OPT['budget']; OBJ=OPT['objectives']
def decode(g,x):
    """Map normalized design to SI/ROS values, without editing physical assumptions."""
    keys=OPT['factors'][g]
    assert len(keys)==len(x) and np.all((np.asarray(x)>=0)&(np.asarray(x)<=1))
    out=dict(extension["fixed"].get(g,{}))
    for k,t in zip(keys,x):
        a,b=OPT['bounds'][k];out[k]=float(a+(b-a)*t)
    return out
def lhs(n,d,seed):
    """Seeded stratified Latin hypercube."""
    return qmc.LatinHypercube(d,seed=seed).random(n=n)
def morris_design(r,d,p,seed):
    """r independent random one-at-a-time paths on an even p-level lattice."""
    assert p>=4 and p%2==0
    rng=np.random.default_rng(seed);X=[];meta=[]
    for i in range(r):
        direction=rng.choice([-1,1],size=d)
        x=rng.integers(0,p//2,size=d)+np.where(direction>0,0,p//2)
        X.append(x.copy());meta.append((i,-1))
        for idx in rng.permutation(d):
            x[idx]+=direction[idx]*(p//2)
            X.append(x.copy());meta.append((i,int(idx)))
    return np.array(X)/(p-1),meta
def morris_result(X,Y,meta,keys,seed):
    """Dimensionless elementary effects for normalized ranges and a scalar response."""
    gradients={k:[] for k in keys}
    for i,(_,j) in enumerate(meta):
        if j<0:continue
        gradients[keys[j]].append((Y[i]-Y[i-1])/(X[i,j]-X[i-1,j]))
    out=[];rng=np.random.default_rng(seed)
    for key,values in gradients.items():
        z=np.array(values);n=len(z);ix=rng.integers(n,size=(BUD['bootstrap_n'],n))
        a,b=np.quantile(abs(z[ix]).mean(axis=1),[.025,.975])
        out.append(dict(factor=key,n=n,mu=z.mean(),mu_star=abs(z).mean(),sigma=z.std(ddof=1),
                  mc_low=a,mc_high=b))
    return sorted(out,key=lambda q:-q['mu_star'])
def sobol_design(n,dim,indices,seed):
    """Independent scrambled QMC A, B and AB_i blocks; inactive factors fixed at midpoint."""
    d=len(indices);assert n>0 and (n&(n-1))==0 and d==len(set(indices))
    u=qmc.Sobol(2*d,scramble=True,seed=seed).random_base2(int(np.log2(n)))
    A=np.full((n,dim),.5);B=A.copy();A[:,indices]=u[:,:d];B[:,indices]=u[:,d:]
    out=[A,B]
    for i in indices:
        z=A.copy();z[:,i]=B[:,i];out.append(z)
    return np.vstack(out)
def jansen_result(Y,n,keys,seed):
    """Jansen S1 and ST. Approximate paired-row bootstrap for finite-design uncertainty."""
    a,b,*mix=np.array(Y).reshape(len(keys)+2,n)
    def estimate(x,y,ab):
        v=np.var(np.concatenate((x,y),axis=-1),axis=-1,ddof=1)
        with np.errstate(invalid='ignore',divide='ignore'):
            return np.where(v>1e-15,1-np.mean((y-ab)**2,axis=-1)/(2*v),np.nan),np.where(
                v>1e-15,np.mean((x-ab)**2,axis=-1)/(2*v),np.nan)
    rng=np.random.default_rng(seed);ix=rng.integers(n,size=(BUD['bootstrap_n'],n))
    out=[]
    for k,z in zip(keys,mix):
        s,t=estimate(a,b,z);ss,tt=estimate(a[ix],b[ix],z[ix])
        row=dict(factor=k,n_base=n,S1=float(s),ST=float(t),variance=np.var(np.r_[a,b],ddof=1))
        for name,dist in [('S1',ss),('ST',tt)]:
            f=dist[np.isfinite(dist)]
            low,hi=np.quantile(f,[.025,.975]) if len(f) else (None,None)
            row.update({name+'_low':low,name+'_high':hi})
        out.append(row)
    return out
def rank_key(rec):
    """Feasibility first; scalar score never compensates for a violation."""
    return (not rec['feasible'],rec['violation'],rec['score'] if rec['score'] is not None else np.inf)
def fronts(pop,scalar=False):
    """Deb feasibility ordering with non-dominated sorting and crowding on feasible points."""
    if scalar:
        for i,r in enumerate(sorted(pop,key=rank_key)):
            r['rank']=i;r['crowding']=0.
        return
    ids=[i for i,r in enumerate(pop) if r['feasible']]
    level=0
    if ids:
        Y=np.array([[pop[i][q] for q in OBJ] for i in ids])
        assert np.all(np.isfinite(Y))
        dominates=np.all(Y[:,None,:]<=Y[None,:,:],axis=2)&np.any(Y[:,None,:]<Y[None,:,:],axis=2)
        count=dominates.sum(axis=0)
        while np.any(count==0):
            keep=np.flatnonzero(count==0)
            D=np.zeros(len(keep))
            for k in range(len(OBJ)):
                order=np.argsort(Y[keep,k],kind='stable');values=Y[keep[order],k]
                if values[-1]-values[0]<=1e-12:continue
                D[order[[0,-1]]]=np.inf
                D[order[1:-1]]+=(values[2:]-values[:-2])/(values[-1]-values[0])
            for i,v in zip(keep,D):
                pop[ids[i]].update(rank=level,crowding=float(v))
            count[keep]=-1;count-=dominates[keep,:].sum(axis=0)
            level+=1
    for i,r in enumerate(sorted((r for r in pop if not r['feasible']),key=rank_key)):
        r['rank']=level+i;r['crowding']=0.
def environmental(pop,n,scalar):
    """Parent+offspring selection. Unitless rank, largest crowding first."""
    fronts(pop,scalar)
    return sorted(pop,key=lambda r:(r['rank'],-r['crowding']))[:n]
def offspring(pop,n,rng):
    """Binary tournament, SBX crossover and polynomial mutation with bounded variables."""
    def tournament():
        i,j=rng.integers(len(pop),size=2)
        return np.asarray(min([pop[i],pop[j]],key=lambda r:(r['rank'],-r['crowding']))['X'])
    children=[];seen={tuple(r['X']) for r in pop}
    while len(children)<n:
        a,b=tournament(),tournament();d=len(a);u=rng.random(d)
        beta=np.where(u<.5,2*u,1./(2-2*u))**(1/16.)
        if rng.random()<.9:
            child=.5*((1+beta)*a+(1-beta)*b)
        else:child=a.copy()
        child=child.clip(0.,1.)
        for j in range(d):
            if rng.random()<1./d:
                v=rng.random();z=child[j]
                if v<.5:child[j]+= (2*v+(1-2*v)*(1-z)**21)**(1/21.)-1
                else:child[j]+=1-(2*(1-v)+(2*v-1)*z**21)**(1/21.)
        child=child.clip(0.,1.)
        if tuple(child) not in seen:children.append(child);seen.add(tuple(child))
    return np.asarray(children)
def parzen(history,rng):
    """Independent truncated-kernel Parzen-style proposal, 20% elite, 64 candidates."""
    h=sorted(history,key=rank_key);X=np.array([r['X'] for r in h])
    n,d=X.shape;k=max(3,int(.2*n));good=X[:k];bad=X[k:]
    def bandwidth(x):return np.clip(np.std(x,axis=0)*len(x)**(-.2),.06,.30)
    def logpdf(x,z):
        bw=bandwidth(x)
        return (logsumexp(-.5*((z[:,None,:]-x[None,:,:])/bw)**2,axis=1)-np.log(len(x)*bw)).sum(axis=1)
    z=good[rng.integers(k,size=64)]+rng.normal(size=(64,d))*bandwidth(good)
    z=1-abs(z%2-1)
    z[-8:]=rng.random((8,d))
    return z[np.argmax(logpdf(good,z)-logpdf(bad,z))]
