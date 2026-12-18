"""Development actuator bandwidth check, SI, rad."""
from refine import e,same_filter,as_rpp
from campaign import batch,opt,full,six
base=dict(e,approach_v=.277,approach_k=1.96,offset_m=.017,park_m=.041,
    heading_gain=.085,pos_gain=.073,long_gain=.22,jv=1.45,jw=14.,av=.58,aw=1.7,gw=7.,gv=5.,
    N=10,guide_gain=.75,R=.11,S=.13,window_m=1.23)
run2=dict(base,approach_v=.292,approach_k=2.08,offset_m=.022,park_m=.038)
run3=dict(run2,jv=1.8,gw=6.4,jw=16.,R=.12,S=.08)
run4=dict(run2,gv=5.7,jv=1.2,gw=8.,jw=11.,N=8,Q_theta=6.5,R=.075,S=.095)
run5=dict(run4,approach_v=.262,offset_m=.024,park_m=.045,Q_y=85.,align=.14)
if __name__=='__main__':
    models={str(i):('G11',cfg) for i,cfg in enumerate([e,base,run2,run3,run4,run5])}
    models.update(G6j=('G6',same_filter(base,six)),G8j=('G8',as_rpp(base)))
    batch('DockPilot',models,[('ideal',opt['train'],[6420],[],'base'),('stress',opt['train'],[6421,6422,6423],full,'base')])
