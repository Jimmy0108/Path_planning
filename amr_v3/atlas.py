from inference import read,ROOT
from planning import World
from events import Truth,DOOR_RECT
from plugins import GROUPS
from baseline import write_rows
import numpy as np,matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Rectangle
from pathlib import Path
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False})
out=Path('reports/maps');out.mkdir(exist_ok=True)
names=dict(M1='直線走廊',M2='狹窄轉角',M3='交錯迷宮',M4='合成病房',M5='密集障礙',M6='行人橫穿',Crowd='多行人繞行',Door='設施門',Block='狹門負對照')
a=[r for r in read('P5')+read('P6') if r['mode']=='shared' and (r['group']!='G7' or r['model']=='corrected_delta')]
events=read('P8');noise=read('P7')
def draw(ax,w):
 ax.set(xlim=(0,w.width),ylim=(0,w.height),aspect='equal',facecolor='#f4f7fa')
 ax.tick_params(labelsize=7,length=0)
 for x,y,X,Y in w.rects:ax.add_patch(Rectangle((x,y),X-x,Y-y,color='#293f53'))
 if w.id=='Door':ax.add_patch(Rectangle((7.4,4.1),.25,1.8,color='#d98825'))
 for x,y,r,v,u in Truth(w,401,'yield').tracks:
  ax.add_patch(plt.Circle((x,y),r,color='#ca5370'));ax.arrow(x,y,6*v,6*u,width=.025,head_width=.24,color='#ca5370')
 ax.scatter(*w.start[:2],c='#00a686',s=40,zorder=5)
 ax.scatter(*w.goal[:2],c='#d46b00',marker='*',s=85,zorder=5)
def path(ax,r):
 d=ROOT/r['run_id']
 if not r['ticks']:return
 p=np.loadtxt(d/'reference.csv',delimiter=',',skiprows=1)
 q=np.loadtxt(d/'ticks.csv.gz',delimiter=',',skiprows=1,usecols=(1,2),ndmin=2)
 ax.plot(*p[:,:2].T,'--',color='#d5962e',lw=2.2)
 ax.plot(*q.T,color='#00749d' if r['success'] else '#c63557',lw=1.3)
 ax.scatter(*q[-1],color='#00749d' if r['success'] else '#c63557',s=12)
table=[]
with PdfPages(out/'AMR_maps.pdf') as pdf:
 for m in list(names)[:5]:
  for g in GROUPS:
   rr=[r for r in a if r['group']==g and r['map_id']==m];ok=[r for r in rr if r['success']]
   table.append(dict(map=m,scene=names[m],group=g,planner=GROUPS[g][0],controller=GROUPS[g][1],success=len(ok),n=len(rr),evidence='Proposed',level='Kinematic Simulation',**{k:np.mean([r[k] for r in ok]) for k in ['navigation_time_s','cte_rmse_m','clearance_lower_m','yaw_rmse_rad','jerk_rms_mps3','velocity_rmse_mps','length_m']}))
 write_rows(out/'scene_metrics.csv',table)
 for m,i,v in [(None,1,'')]+[(m,i,'') for m in list(names)[:5] for i in (1,2,3)]+[(m,1,v) for m in ('M6','Crowd') for v in ('reactive','yield')]+[('Door',1,'door_valid')]:
  fig,axes=plt.subplots(3,3,figsize=(13.4,10.2))
  fig.subplots_adjust(.04,.06,.97,.89,.11,.33)
  fig.text(.055,.944,'AMR   /   '+('合成場景總覽' if not m else m+'  '+names[m]+'   '+(v or '路線 '+str(i))),fontsize=20,color='#153b50',weight='bold')
  fig.text(.055,.912,'單位 m     綠點 起點    橘星 終點    粉紅 行人起始位置與運動方向    橙線 參考路徑    藍線 抵達    紅線 失敗    種子 401',fontsize=10)
  for ax,g in zip(axes.flat,GROUPS if m else names):
   w=World(m or g,i);draw(ax,w)
   if m:
    r=next(r for r in (events if v else a) if r['group']==g and r['map_id']==m and r['route']==i and r['seed']==401 and (not v or r['variant']==v))
    path(ax,r);title=g+'  '+' + '.join(GROUPS[g])+'   '+(str(round(r['navigation_time_s'],1))+' s' if r['success'] else r['failure_reason'])
   else:title=g+'   '+names[g]
   ax.set_title(title,fontsize=10,color='#143d52')
  fig.text(.055,.015,'Proposed   /   Kinematic Simulation      開發地圖與模擬軌跡。每頁列一組起終點。靜態場景採共同末端控制，G7 採修正版。',fontsize=9)
  pdf.savefig(fig)
  if not m:fig.savefig(out/'overview.png',dpi=130)
  plt.close(fig)
