"""Pilot figure. SI units except labelled cm."""
import csv,numpy as np,matplotlib.pyplot as plt,json
from pathlib import Path
from matplotlib.patches import Circle
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'axes.spines.right':False,'axes.spines.top':False})
fig=plt.figure(figsize=(12,8),layout='constrained')
gs=fig.add_gridspec(2,3,height_ratios=[1,1.5])
c=['#236383','#cb6416','#168574']
for i,(k,title) in enumerate([('global_ref_cm','參考線橫向 RMSE（cm）'),('start_peak_cm','起步 3 秒最大偏移（cm）'),('jerk_rms_mps3','線性 Jerk RMS（m/s³）')]):
 rows=[r for r in csv.DictReader(open('reports/preview/summary.csv',encoding='utf-8-sig')) if r['variant']=='shared0']
 ax=fig.add_subplot(gs[0,i]);v=[float(r[k]) for r in rows];bars=ax.bar(['G10','G11','G12'],v,color=c,width=.55)
 ax.bar_label(bars,fmt='%.2f',padding=3);ax.set_ylim(0,1.27*max(v));ax.set_title(title)
ax=fig.add_subplot(gs[1,:]);ax.set_aspect('equal');ax.set_xlim(.7,11.2);ax.set_ylim(3.2,6.85)
for i,g in enumerate(['G10','G11','G12']):
 p=next(Path('results/Events').glob('*blocked_lane*'+g))
 xy=np.loadtxt(p/'ticks.csv.gz',skiprows=1,delimiter=',',usecols=(1,2))
 if i==2:
  path=np.array(next(t for t in json.load(open(p/'events.json')) if t['state']=='DETOUR')['path_xy_m'])
  ax.plot(*path.T,'--',color='#864ca9',label='候選參考線',lw=2)
 ax.plot(*xy.T,color=c[i],lw=2.5,ls=['-','--','-'][i],label=g)
 ax.scatter(*xy[-1],color=c[i],s=50)
ax.add_patch(Circle((6,5),.23,color='#b83850'));ax.text(6,5.37,'靜止障礙',ha='center')
ax.text(3.85,5.31,'G10、G11 停等',ha='center');ax.text(10.6,5.32,'G12 抵達',ha='center')
ax.set_xlabel('x (m)');ax.set_ylabel('y (m)');ax.set_title('M6 固定阻擋  /  車軸中心軌跡，單一測例')
ax.legend(ncol=4,loc='upper center');fig.suptitle('G10–G12  開發測試    |    上排為 15 條理想路線的共同停靠均值',fontsize=16)
fig.savefig('reports/pilot.png',dpi=160)
