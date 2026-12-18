"""Compact development comparison using observed runs."""
from pathlib import Path
import csv,matplotlib.pyplot as plt
p=Path('reports/tune11');rr=list(csv.DictReader(open(p/'results.csv',encoding='utf-8-sig')))
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False})
fig,axes=plt.subplots(2,3,figsize=(11.5,6.6))
for ax,(metric,unit) in zip(axes.flat,[('valid','完整可行率 (%)'),('global_ref_cm','橫向 RMSE (cm)'),('navigation_time_s','任務時間 (s)'),('clearance_lower_m','平均最小淨空 (m)'),('jerk_rms_mps3','Jerk RMS (m/s³)'),('resource_ms','每趟運算成本 (ms)')]):
 for j,lab in enumerate(['G6','G11_base','G11_tuned']):
  a=[next(r for r in rr if r['stage']==s and r['model']==lab) for s in ['ideal','stress']]
  z=[float(r[metric])*(100/float(r['n']) if metric=='valid' else 1) for r in a]
  bars=ax.bar([i+.27*(j-1) for i in range(2)],z,.25,color=['#243c58','#9eafb8','#078775'][j],label=['G6','原 G11','調整後 G11'][j])
  ax.bar_label(bars,fmt='%.2f' if max(z)<10 else '%.1f',fontsize=8,padding=3)
 ax.set_yticks([]);ax.set_xticks([0,1],['理想 15 條','全擾動 60 次']);ax.set_title(unit,fontsize=11);ax.margins(y=.23)
fig.legend(*axes[0,0].get_legend_handles_labels(),ncol=3,loc='upper center',bbox_to_anchor=(.5,.956))
fig.subplots_adjust(left=.03,right=.98,top=.84,bottom=.12,hspace=.45)
fig.suptitle('Hybrid A*   /   G11 參數調整與 G6 對照',weight='bold')
fig.text(.04,.025,'Proposed  ·  Kinematic Simulation     連續指標以各組完整可行任務計算。配對比較請見 paired。兩條擾動路線各 30 顆新種子。',fontsize=10)
fig.savefig(p/'comparison.png',dpi=160)
