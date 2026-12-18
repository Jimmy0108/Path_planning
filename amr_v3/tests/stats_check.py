"""Analytic checks of paired inference, empty arms and confidence interval handling."""
import numpy as np
from inference import wilson,describe,delta
assert np.allclose(wilson(30,30),[.8864866068260312,1.])
assert np.allclose(wilson(0,30),[0.,.11351339317396876])
assert wilson(0,0)==(None,None)
assert describe([1.])['sd'] is None and describe([])['n']==0
assert describe([1,2,3,4])['iqr']==1.5
def item(i,s,success,val):
    return dict(map_id='M'+str(i),route=1,seed=s,success=success,cte_rmse_m=val,ticks=5)
a=[item(1,401,True,5.),item(1,402,False,2.),item(2,401,True,9.),item(2,402,True,9.)]
b=[item(2,401,True,8.),item(1,401,True,4.)]
s,d=delta(a,b,'P5_seeded','test',('success','cte_rmse_m'))
assert s['mean']==-.25 and s['n']==4 and d['mean']==1 and d['n']==3 and d['n_clusters']==2
assert d['low']==1 and d['high']==1
print('Wilson, valid denominator, bootstrap pairing PASS')
