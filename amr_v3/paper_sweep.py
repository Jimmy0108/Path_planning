"""Eq.24 weight response on the development routes. No holdout or controller tuning."""
from baseline import ROUTES,write_rows,record_plan
from planning import World,Planners
from storage import ROOT,snapshot,dump
import numpy as np
def run():
    """0:0.1:2, d_v in m, w_v dimensionless. Preserve all raw paths."""
    stage='Eq24';sha=snapshot(stage);lab=Planners(ROOT/stage/'_plans')
    work=[(World(m,i),'PaperGrid',{'wv':k/10}) for m,i in ROUTES for k in range(21)]
    result=[]
    try:
        lab.prepare(work)
        for w,planner,adj in work:
            p=lab.plan(w,planner,adj)
            rec=record_plan(stage,sha,w,'G7',f'w{round(10*adj["wv"]):02d}',p)
            sk=w.a['skeleton'].astype(bool)
            assert np.max(w.a['dV'][sk])==0
            # For graph nodes already on skeleton, added score vanishes identically.
            rec.update(w_v=adj['wv'],max_node_term_on_skeleton_m=np.max(w.a['dV'][sk])*adj['wv'])
            if rec['success']:
                ix,iy=np.floor(p.path[:,:2]/w.a['h'].item()).astype(int).T
                rec['mean_dv_m']=float(np.mean(w.a['dV'][iy,ix]))
            result.append(rec)
    finally:lab.close()
    for name,i in ROUTES:
        r=[t for t in result if t['map_id']==name and t['route']==i]
        assert len(r)==21
        assert r[0]['raw_hash']==__import__('json').loads((ROOT/'P2'/f'{name}_{i}_G2'/'metrics.json').read_text())['raw_hash']
        assert r[8]['raw_hash']==__import__('json').loads((ROOT/'P2'/f'{name}_{i}_G7'/'metrics.json').read_text())['raw_hash']
    write_rows(ROOT/stage/'summary.csv',result)
    print('Eq.24',len(result),'trials, w=0 and 0.8 reproduce P2 references.')
if __name__=='__main__':run()
