"""Development terminal and preview refinement. SI, rad."""
from scout import d
from campaign import batch,opt,full,six
e=dict(d,adapt_scale=True,fine_dock=True)
f=dict(e,heading_gain=.086,pos_gain=.042,long_gain=.18)
h=dict(f,jv=1.45,jw=11.,av=.54,gw=7.5,gv=5.3)
k=dict(h,N=10,Q_y=98.,Q_theta=6.,R=.115,S=.14,guide_gain=.55,chord=.085)
def same_filter(cfg,base):
    """Keep downstream filtering, observation and docking settings, SI/rad."""
    return dict(base,**{k:cfg[k] for k in 'observer adapt_scale window_m guard jerk_control fine_dock heading_gain pos_gain long_gain jv jw av aw gv gw inner_yaw approach_v approach_k offset_m park_m'.split() if k in cfg})
def as_rpp(cfg):
    """Only settings that apply to RPP and Hybrid, SI."""
    return same_filter(cfg,{k:cfg[k] for k in ['speed','lookahead','reg_radius','lambda_D','lambda_S']})
if __name__=='__main__':
    variants={g:('G11',cfg) for g,cfg in [('A_orig',d),('B_scale',dict(d,adapt_scale=True)),('C_fine',e),('D_gain',f),('E_slew',h),('F_mpc',k)]}
    variants.update(G6j=('G6',same_filter(k,six)),G8j=('G8',as_rpp(k)))
    batch('Refine',variants,[('ideal',opt['train'],[6410],[],'base'),('stress',opt['train'],[6411,6412,6413],full,'base')])
