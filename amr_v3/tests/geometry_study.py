"""P1/P2 companion: ASSUMED geometry sensitivity, entry logic, numerical checks."""
import numpy as np,math
from pathlib import Path
from scipy.io import loadmat
from scipy.ndimage import distance_transform_edt, label
from baseline import ROUTES,BASE,prior,write_rows
from planning import World,pose_chain,validate
from events import entry_projection
from amr_math import Geometry
from plugins import A,W
from storage import dump,digest
def compare():
    """Revalidate the same reference with alternate exterior dimensions, in m, rad."""
    rows=[]
    for name,i in ROUTES:
        w=World(name,i)
        for group in BASE:
            plan=prior('P2',f'{name}_{i}_{group}')
            for scale in (.90,1.,1.1,1.2):
                L=A['length_m']*scale;B=A['width_m']*scale
                geo=Geometry(L,B,.01,w.rects.tolist())
                lo=d=None
                if plan.info['plan_success']:
                    lo,d,_=geo.path_gap(pose_chain(w,plan.path))
                rows.append(dict(evidence='Proposed',level='Offline',case='ASSUMED',map=name,route=i,group=group,
                      raw_hash=plan.info['raw_hash'],length_m=L,width_m=B,scale=scale,sampled_m=d,lower_m=lo,
                      condition='original_plan_failed' if lo is None else ('safe' if lo>=A['d_safe_m'] else 'below_margin')))
    write_rows('results/geometry/stress.csv',rows)
def aperture():
    """Eq.26 static dimensions vs rotated projection, plus Eq.27 pinhole test, SI."""
    rows=[]; L=A['length_m'];B=A['width_m'];margin=A['d_safe_m']
    for Wd in np.round(np.arange(.7,1.5001,.05),2):
        for phi in np.arange(0,91,5)*math.pi/180:
            body=B*abs(math.cos(phi))+L*abs(math.sin(phi))
            length=L*abs(math.cos(phi))+B*abs(math.sin(phi))
            gap=Geometry(L,B,.01,[[0,-1,2,-Wd/2],[0,Wd/2,2,1]]).gap([1,0,phi])
            assert abs(gap-max(0.,(Wd-body)/2))<1e-10
            ok=Wd>=body+2*margin-1e-10 and 2>=length+2*margin
            rows.append(dict(evidence='Proposed',level='Offline',opening_m=Wd,yaw_rad=phi,projected_width_m=body,
                       Eq26=(Wd>B and 2>L),corrected=ok,measured_geometry_gap_m=gap,assumed_margin_m=margin))
    write_rows('results/geometry/aperture.csv',rows)
    K=np.array([[500.,0,320],[0,500.,240],[0,0,1.]])
    T=np.array([[0,0,1.,1],[-1.,0,0,2.],[0,-1,0,1],[0,0,0,1]])
    assert np.allclose(entry_projection(K,[420,290],2.,T),[3.,1.6,.8])
    bad=False
    try:entry_projection(K,[420,290],-2.,T)
    except ValueError:bad=True
    assert bad
    dump('results/geometry/camera.json',dict(level='Offline',evidence='Reproduced',assumed='synthetic intrinsics/extrinsics',
         K=K,T=T,pixel=[420,290],depth_m=2,xyz_m=entry_projection(K,[420,290],2.,T),negative_depth_rejected=bad))
def topology():
    """Check the nearest-label field, connectivity and approximate graph, m and cells."""
    from scipy.ndimage import convolve
    rows=[]
    for name in ('M1','M2','M3','M4','M5','M6','Crowd','Door','Block','Test'):
        w=World(name);a=w.a
        sk=a['skeleton'].astype(bool); occ=a['occ'].astype(bool)
        dist=distance_transform_edt(~occ)*W['resolution_m']
        dv=distance_transform_edt(~sk)*W['resolution_m']
        err=max(abs(dist-a['D']).max(),abs(dv-a['dV']).max())
        assert err<2e-6 and not (occ&sk).any()
        deg=convolve(sk.astype(int),np.ones((3,3),int),mode='constant')-sk
        cc=label(sk,np.ones((3,3)))[1]
        assert cc==1
        rows.append(dict(evidence='Proposed',level='Offline',map_id=name,cells=sk.size,
            occupied=occ.sum(),skeleton_before=a['unpruned'].sum(),skeleton_after=sk.sum(),
            max_edt_difference_m=err,cc=cc,endpoints=(sk&(deg==1)).sum(),junction_pixels=(sk&(deg>2)).sum(),
            nearest_label_boundary=a['labelBoundary'].sum(),sha256=w.map_hash))
        # Save each undirected 8-neighbour link once. Diagonal lengths are metric.
        yy,xx=np.nonzero(sk); idx=np.full(sk.shape,-1,int);idx[yy,xx]=np.arange(len(xx)); edges=[]
        for k,(y,x) in enumerate(zip(yy,xx)):
            for dy,dx in [(1,0),(0,1),(1,1),(1,-1)]:
                if 0<=y+dy<sk.shape[0] and 0<=x+dx<sk.shape[1] and sk[y+dy,x+dx]:
                    edges.append([k,idx[y+dy,x+dx],W['resolution_m']*math.hypot(dx,dy)])
        np.savez_compressed('results/geometry/'+name+'_graph.npz',xy_m=(np.c_[xx,yy]+.5)*W['resolution_m'],links_ij_m=edges)
    write_rows('results/geometry/topology.csv',rows)
if __name__=='__main__':
    Path('results/geometry').mkdir()
    aperture();topology();compare()
    print('Offline geometry, aperture, topology, Eq.27 PASS')
